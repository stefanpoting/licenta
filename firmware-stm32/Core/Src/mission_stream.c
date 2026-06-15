/**
 * @file mission_stream.c
 * @brief Real-time UART streaming implementation
 */

#include "main.h"
#include "mission_stream.h"
#include <string.h>
#include <stdio.h>

/* Stream state */
static bool streamer_enabled = false;

/* Declared in main_stm32.c */
extern UART_HandleTypeDef huart2;

void mission_stream_init(bool enable_streaming)
{
    streamer_enabled = enable_streaming;
}

static void mission_stream_send(const uint8_t *data, uint32_t length)
{
    if (!streamer_enabled) return;

    /* Send raw bytes to UART2 */
    HAL_UART_Transmit(&huart2, (uint8_t*)data, length, 100);
}

static void send_sync_header(void)
{
    uint8_t sync[2] = {0xAA, 0x55};
    mission_stream_send(sync, 2);
}

void mission_stream_lidar_point(float angle_deg, uint16_t distance_mm, uint32_t timestamp_ms)
{
    if (!streamer_enabled) return;

    StreamLidarPoint packet;
    packet.type = STREAM_TYPE_LIDAR_POINT;
    packet.angle_deg = angle_deg;
    packet.distance_mm = distance_mm;
    packet.timestamp_ms = timestamp_ms;

    send_sync_header();
    mission_stream_send((uint8_t*)&packet, sizeof(StreamLidarPoint));
}

void mission_stream_robot_state(RobotState *robot, uint32_t timestamp_ms)
{
    if (!streamer_enabled || !robot) return;

    StreamRobotState packet;
    packet.type = STREAM_TYPE_ROBOT_STATE;
    packet.pos_x_mm = robot->pos_x_mm;
    packet.pos_y_mm = robot->pos_y_mm;
    packet.heading_deg = robot->heading_deg;
    packet.command = (uint8_t)robot->current_cmd;
    packet.timestamp_ms = timestamp_ms;
    packet.obstacle_count = robot->obstacle_avoidances;

    send_sync_header();
    mission_stream_send((uint8_t*)&packet, sizeof(StreamRobotState));
}
