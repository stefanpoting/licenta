/**
 * @file lidar_parser.c
 * @brief M1C1_MiniV2 (CSPC) LIDAR packet parser — STM32 implementation
 *
 * Verified against real hardware. See lidar_parser.h for the frame layout.
 * The sensor sends direct AA 55 packets — there is NO outer A5 5A wrapper.
 *
 * Threading model:
 *   lidar_parser_feed_byte() runs in DMA ISR context. It decodes complete
 *   frames inline and pushes each valid point to a lock-free ring buffer.
 *   lidar_parser_get_next_point() runs in the main thread and pops.
 *   Single-core Cortex-M4, ring_write is volatile — no locks needed.
 */

#include "lidar_parser.h"
#include <math.h>
#include <string.h>

#define LIDAR_HEADER_1         0xAA
#define LIDAR_HEADER_2         0x55
#define LIDAR_FRAME_TYPE_SCAN  0x00
#define LIDAR_MAX_SAMPLES      64
#define LIDAR_HEADER_LEN       10
#define LIDAR_BYTES_PER_POINT  3

/* raw angle is in 0.01° units → 1 raw = (π / 18000) rad */
#define ANGLE_SCALE            (M_PI / 18000.0f)

/* Valid distance window (mm) */
#define DIST_MIN_MM            100u
#define DIST_MAX_MM            8000u

/* ── Init ─────────────────────────────────────────────────────────────────── */

void lidar_parser_init(LidarParser *parser)
{
    memset(parser, 0, sizeof(*parser));
}

/* ── Ring push (ISR-safe, lock-free) ──────────────────────────────────────── */

static inline void push_point(LidarParser *parser, uint16_t dist_mm, float angle_rad)
{
    uint16_t next_write = (parser->ring_write + 1u) & LIDAR_RING_MASK;
    if (next_write == parser->ring_read) {
        /* Ring full — main thread is behind. Drop to protect the buffer. */
        parser->error_count++;
        return;
    }
    parser->ring_dist [parser->ring_write] = dist_mm;
    parser->ring_angle[parser->ring_write] = angle_rad;
    parser->ring_write = next_write;
}

/* ── Frame decoder ────────────────────────────────────────────────────────── */

static void decode_frame(LidarParser *parser, const uint8_t *packet)
{
    uint8_t num_samples = packet[3];

    uint16_t start_raw = (uint16_t)packet[4] | ((uint16_t)packet[5] << 8);
    uint16_t end_raw   = (uint16_t)packet[6] | ((uint16_t)packet[7] << 8);

    float start_angle = start_raw * ANGLE_SCALE;
    float end_angle   = end_raw   * ANGLE_SCALE;
    if (end_angle < start_angle) {
        end_angle += 2.0f * (float)M_PI;
    }

    float step = 0.0f;
    if (num_samples > 1) {
        step = (end_angle - start_angle) / (float)(num_samples - 1);
    }

    for (uint16_t i = 0; i < num_samples; i++) {
        uint16_t idx = LIDAR_HEADER_LEN + i * LIDAR_BYTES_PER_POINT;
        /* packet[idx] is quality/intensity, currently unused */
        uint16_t dist_mm = (uint16_t)packet[idx + 1] | ((uint16_t)packet[idx + 2] << 8);

        if (dist_mm < DIST_MIN_MM || dist_mm > DIST_MAX_MM) {
            continue;  /* out of range — skip, but don't count as error */
        }

        float angle = start_angle + (float)i * step;
        while (angle >= 2.0f * (float)M_PI) angle -= 2.0f * (float)M_PI;
        while (angle < 0.0f)                angle += 2.0f * (float)M_PI;

        push_point(parser, dist_mm, angle);
    }

    parser->frame_count++;
}

/* ── Feed byte (ISR context) ──────────────────────────────────────────────── */

void lidar_parser_feed_byte(LidarParser *parser, uint8_t byte)
{
    if (parser->buf_pos >= sizeof(parser->buffer)) {
        /* Buffer full without finding a frame — resync starting with this byte. */
        parser->buffer[0] = byte;
        parser->buf_pos = 1;
        return;
    }

    parser->buffer[parser->buf_pos++] = byte;

    /* Try to decode one frame from the start of the buffer.
     * The loop handles resync when the first bytes aren't AA 55. */
    while (parser->buf_pos >= LIDAR_HEADER_LEN) {
        if (parser->buffer[0] != LIDAR_HEADER_1 ||
            parser->buffer[1] != LIDAR_HEADER_2) {
            /* Shift one byte forward and keep searching. */
            memmove(parser->buffer, &parser->buffer[1], parser->buf_pos - 1);
            parser->buf_pos--;
            continue;
        }

        uint8_t packet_type = parser->buffer[2];
        uint8_t num_samples = parser->buffer[3];

        /* Scan packets are type 0x00 with 1..64 points. Anything else means
         * we landed on an AA 55 that isn't actually a scan header. */
        if (packet_type != LIDAR_FRAME_TYPE_SCAN ||
            num_samples == 0 || num_samples > LIDAR_MAX_SAMPLES) {
            memmove(parser->buffer, &parser->buffer[1], parser->buf_pos - 1);
            parser->buf_pos--;
            parser->error_count++;
            continue;
        }

        uint16_t frame_len = LIDAR_HEADER_LEN + (uint16_t)num_samples * LIDAR_BYTES_PER_POINT;

        if (parser->buf_pos < frame_len) {
            /* Need more bytes — keep buffer intact. */
            return;
        }

        decode_frame(parser, parser->buffer);

        /* Drop the consumed frame. */
        uint16_t rem = parser->buf_pos - frame_len;
        if (rem > 0) {
            memmove(parser->buffer, &parser->buffer[frame_len], rem);
        }
        parser->buf_pos = rem;
        return;
    }
}

/* ── Get next point (main thread) ────────────────────────────────────────── */

LidarFrame *lidar_parser_get_next_point(LidarParser *parser)
{
    static LidarFrame frame;

    if (parser->ring_read == parser->ring_write) {
        return NULL;  /* ring empty */
    }

    frame.distance_mm = parser->ring_dist [parser->ring_read];
    frame.angle_rad   = parser->ring_angle[parser->ring_read];
    frame.valid       = true;

    parser->ring_read = (parser->ring_read + 1u) & LIDAR_RING_MASK;
    parser->points_extracted++;

    return &frame;
}

/* ── Stats ────────────────────────────────────────────────────────────────── */

void lidar_parser_get_stats(LidarParser *parser,
                             uint32_t *total_frames,
                             uint32_t *errors)
{
    *total_frames = parser->frame_count;
    *errors       = parser->error_count;
}

/* ── Synthetic packet (testing without real LIDAR) ────────────────────────── */

void lidar_parser_generate_synthetic_packet(LidarParser *parser,
                                             uint32_t packet_num)
{
    /* Build one AA 55 frame with 25 points spanning ~5° of rotation and feed
     * it through the normal feed_byte path so the full pipeline is exercised. */
    const uint8_t num_samples = 25;
    const uint16_t frame_len = LIDAR_HEADER_LEN + (uint16_t)num_samples * LIDAR_BYTES_PER_POINT;

    uint8_t frame[LIDAR_HEADER_LEN + LIDAR_MAX_SAMPLES * LIDAR_BYTES_PER_POINT];
    frame[0] = LIDAR_HEADER_1;
    frame[1] = LIDAR_HEADER_2;
    frame[2] = LIDAR_FRAME_TYPE_SCAN;
    frame[3] = num_samples;

    /* Sweep in 0.01° units: each synthetic frame advances ~5° (500 raw). */
    uint16_t start = (uint16_t)((packet_num * 500u) % 36000u);
    uint16_t end   = (uint16_t)((start + 500u) % 36000u);
    frame[4] = (uint8_t)(start & 0xFF);
    frame[5] = (uint8_t)(start >> 8);
    frame[6] = (uint8_t)(end & 0xFF);
    frame[7] = (uint8_t)(end >> 8);
    frame[8] = 0x00;  /* checksum placeholder — parser does not validate */
    frame[9] = 0x00;

    for (uint16_t i = 0; i < num_samples; i++) {
        uint16_t distance_mm = 800u + (uint16_t)(400.0f * (sinf(3.14159f * (float)i / 12.0f) + 1.0f));
        if (distance_mm < DIST_MIN_MM) distance_mm = DIST_MIN_MM;
        if (distance_mm > DIST_MAX_MM) distance_mm = DIST_MAX_MM;
        uint16_t idx = LIDAR_HEADER_LEN + i * LIDAR_BYTES_PER_POINT;
        frame[idx]     = 0xFD;  /* dummy quality byte */
        frame[idx + 1] = (uint8_t)(distance_mm & 0xFF);
        frame[idx + 2] = (uint8_t)(distance_mm >> 8);
    }

    for (uint16_t i = 0; i < frame_len; i++) {
        lidar_parser_feed_byte(parser, frame[i]);
    }
}
