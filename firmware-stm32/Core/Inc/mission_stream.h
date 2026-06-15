/**
 * @file mission_stream.h
 * @brief Real-time UART streaming for live visualization
 * 
 * Sends LIDAR points and robot state over UART2 to Python visualizer
 * Uses fixed-size binary packets for efficient streaming
 */

#ifndef MISSION_STREAM_H
#define MISSION_STREAM_H

#include <stdint.h>
#include <stdbool.h>
#include "robot_navigation.h"

/* Packet type identifiers */
#define STREAM_TYPE_LIDAR_POINT  0x50  /* 'P' for point */
#define STREAM_TYPE_ROBOT_STATE  0x52  /* 'R' for robot */

/* Packet structures (binary format, little-endian) */

typedef struct {
    uint8_t type;           /* STREAM_TYPE_LIDAR_POINT */
    float angle_deg;        /* 4 bytes */
    uint16_t distance_mm;   /* 2 bytes */
    uint32_t timestamp_ms;  /* 4 bytes */
    /* Total: 11 bytes */
} __attribute__((packed)) StreamLidarPoint;

typedef struct {
    uint8_t type;              /* STREAM_TYPE_ROBOT_STATE */
    float pos_x_mm;            /* 4 bytes */
    float pos_y_mm;            /* 4 bytes */
    float heading_deg;         /* 4 bytes */
    uint8_t command;           /* 1 byte */
    uint32_t timestamp_ms;     /* 4 bytes */
    uint32_t obstacle_count;   /* 4 bytes */
    /* Total: 22 bytes */
} __attribute__((packed)) StreamRobotState;

/**
 * Initialize streaming (opens UART if needed)
 * @param enable: true to enable streaming, false to disable
 */
void mission_stream_init(bool enable_streaming);

/**
 * Send LIDAR point to Python visualizer
 * @param angle_deg: point angle in degrees (0-360)
 * @param distance_mm: distance in millimeters
 * @param timestamp_ms: mission time in milliseconds
 */
void mission_stream_lidar_point(float angle_deg, uint16_t distance_mm, uint32_t timestamp_ms);

/**
 * Send robot state to Python visualizer
 * @param robot: robot state structure
 * @param timestamp_ms: mission time in milliseconds
 */
void mission_stream_robot_state(RobotState *robot, uint32_t timestamp_ms);

#endif /* MISSION_STREAM_H */
