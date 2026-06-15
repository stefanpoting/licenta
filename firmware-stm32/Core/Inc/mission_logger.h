/**
 * @file mission_logger.h
 * @brief Mission data logging for STM32
 *
 * Stores LIDAR points and robot state snapshots in a fixed-size RAM buffer
 * as packed binary records. Read back later via mission_logger_get_buffer().
 */

#ifndef MISSION_LOGGER_H
#define MISSION_LOGGER_H

#include <stdint.h>
#include <stdbool.h>
#include "robot_navigation.h"

/* Log entry types */
typedef enum {
    LOG_TYPE_FRAME_START = 0x01,   /* Mission start */
    LOG_TYPE_LIDAR_FRAME = 0x02,   /* Single LIDAR frame */
    LOG_TYPE_ROBOT_STATE = 0x04,   /* Robot state snapshot */
} LogEntryType;

/* Binary format structures */
typedef struct __attribute__((packed)) {
    uint8_t type;
    uint32_t timestamp_ms;
} LogHeader;

typedef struct __attribute__((packed)) {
    LogHeader hdr;
    float angle_deg;
    uint16_t distance_mm;
} LogLidarFrame;

typedef struct __attribute__((packed)) {
    LogHeader hdr;
    float pos_x_mm;
    float pos_y_mm;
    float heading_deg;
    uint8_t command;
    uint32_t obstacle_count;
} LogRobotState;

/* Logger state */
typedef struct {
    uint32_t total_entries;
    uint32_t start_time_ms;
    bool logging_active;

    /* Buffer for storing data (in real system, would write to SD/Flash) */
    uint8_t *buffer;
    uint32_t buffer_size;
    uint32_t buffer_pos;
} MissionLogger;

/**
 * Initialize mission logger
 * buffer: memory buffer to store log data
 * size: size of buffer in bytes
 */
void mission_logger_init(MissionLogger *logger, uint8_t *buffer, uint32_t size);

/**
 * Start mission logging
 */
void mission_logger_start(MissionLogger *logger);

/**
 * Log LIDAR frame
 */
void mission_logger_lidar_frame(MissionLogger *logger, float angle_deg, uint16_t distance_mm);

/**
 * Log robot state
 */
void mission_logger_robot_state(MissionLogger *logger, RobotState *robot);

/**
 * Get current log buffer
 */
uint8_t* mission_logger_get_buffer(MissionLogger *logger, uint32_t *size);

/**
 * Increment millisecond timestamp. Called from SysTick_Handler.
 */
void mission_logger_tick(void);

#endif /* MISSION_LOGGER_H */
