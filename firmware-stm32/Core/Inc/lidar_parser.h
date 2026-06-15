/**
 * @file lidar_parser.h
 * @brief M1C1_MiniV2 (CSPC) LIDAR parser for STM32
 *
 * Protocol (verified against real hardware via the PC-side Python parser):
 *   Frames are direct AA 55 packets (NO outer A5 5A wrapper).
 *
 *   [0-1]    AA 55              sync header
 *   [2]      00                 packet type (0x00 = scan)
 *   [3]      N                  points in this frame (1..64)
 *   [4-5]    start_angle_raw    little-endian, 0.01° units
 *   [6-7]    end_angle_raw      little-endian, 0.01° units
 *   [8-9]    checksum           format unknown — NOT validated here
 *   [10..]   N * 3 bytes        each point = [quality, dist_lo, dist_hi]
 *   total    10 + 3*N           e.g. 85 bytes for N=25
 *
 * UART: 153600 baud, 8N1.
 *
 * Architecture:
 *   lidar_parser_feed_byte() — called from DMA interrupt context (USART1 RX).
 *   Accumulates bytes, decodes complete frames, and pushes each valid point
 *   into a lock-free power-of-2 ring buffer.
 *
 *   lidar_parser_get_next_point() — called from main thread. Pops one point
 *   from the ring buffer per call.
 */

#ifndef LIDAR_PARSER_H
#define LIDAR_PARSER_H

#include <stdint.h>
#include <stdbool.h>

/* Single LIDAR measurement */
typedef struct {
    float    angle_rad;
    uint16_t distance_mm;
    bool     valid;
} LidarFrame;

/* Ring buffer depth — must be a power of 2 */
#define LIDAR_RING_SIZE  256u
#define LIDAR_RING_MASK  (LIDAR_RING_SIZE - 1u)

typedef struct {
    /* Frame-decode buffer (ISR side).
     * Must hold one full AA 55 packet; worst case is 10 + 3*64 = 202 bytes. */
    uint8_t  buffer[256];
    uint16_t buf_pos;

    /* Lock-free ring buffer: ISR writes, main reads */
    uint16_t ring_dist[LIDAR_RING_SIZE];
    float    ring_angle[LIDAR_RING_SIZE];
    volatile uint16_t ring_write;   /* incremented by ISR / feed_byte */
    uint16_t          ring_read;    /* incremented by get_next_point  */

    /* Statistics */
    uint32_t frame_count;       /* complete frames decoded           */
    uint32_t error_count;       /* malformed headers / dropped points */
    uint32_t points_extracted;  /* points handed out via get_next_point */
} LidarParser;

/* ── API ──────────────────────────────────────────────────────────────────── */

/** Initialise (zero) the parser. Call once at startup. */
void lidar_parser_init(LidarParser *parser);

/**
 * Feed one raw UART byte.
 * Safe to call from DMA interrupt context.
 * Accumulates bytes, decodes AA 55 frames, pushes each valid point to the ring.
 */
void lidar_parser_feed_byte(LidarParser *parser, uint8_t byte);

/**
 * Pop the next decoded point from the ring buffer.
 * Call from main thread only.
 * Returns pointer to a static LidarFrame, or NULL when the ring is empty.
 */
LidarFrame *lidar_parser_get_next_point(LidarParser *parser);

/**
 * Inject a synthetic scan frame for hardware-less testing.
 * Generates one AA 55 frame with 25 points spanning ~5° of rotation.
 */
void lidar_parser_generate_synthetic_packet(LidarParser *parser, uint32_t packet_num);

/** Fill *total_frames and *errors with current statistics. */
void lidar_parser_get_stats(LidarParser *parser,
                             uint32_t *total_frames,
                             uint32_t *errors);

#endif /* LIDAR_PARSER_H */
