/**
 * @file mission_logger.c
 * @brief Mission logging implementation
 */

#include "mission_logger.h"
#include <string.h>
#include <stdio.h>

uint32_t g_timestamp_ms = 0;

void mission_logger_init(MissionLogger *logger, uint8_t *buffer, uint32_t size)
{
    logger->total_entries = 0;
    logger->start_time_ms = 0;
    logger->logging_active = false;
    logger->buffer = buffer;
    logger->buffer_size = size;
    logger->buffer_pos = 0;
    
    memset(buffer, 0, size);
}

void mission_logger_start(MissionLogger *logger)
{
    logger->logging_active = true;
    logger->start_time_ms = g_timestamp_ms;
    logger->buffer_pos = 0;
    logger->total_entries = 0;
    
    /* Log start marker */
    if (logger->buffer_pos + sizeof(LogHeader) <= logger->buffer_size)
    {
        LogHeader hdr;
        hdr.type = LOG_TYPE_FRAME_START;
        hdr.timestamp_ms = 0;
        
        memcpy(&logger->buffer[logger->buffer_pos], &hdr, sizeof(LogHeader));
        logger->buffer_pos += sizeof(LogHeader);
        logger->total_entries++;
        
        printf("[LOGGER] Mission started\r\n");
    }
}

void mission_logger_lidar_frame(MissionLogger *logger, float angle_deg, uint16_t distance_mm)
{
    if (!logger->logging_active) return;

    uint32_t required = sizeof(LogLidarFrame);

    if (logger->buffer_pos + required > logger->buffer_size) {
        return;  /* buffer full — silently drop, main.c reports stats periodically */
    }

    LogLidarFrame entry;
    entry.hdr.type = LOG_TYPE_LIDAR_FRAME;
    entry.hdr.timestamp_ms = g_timestamp_ms - logger->start_time_ms;
    entry.angle_deg = angle_deg;
    entry.distance_mm = distance_mm;
    
    memcpy(&logger->buffer[logger->buffer_pos], &entry, sizeof(LogLidarFrame));
    logger->buffer_pos += sizeof(LogLidarFrame);
    logger->total_entries++;
}

void mission_logger_robot_state(MissionLogger *logger, RobotState *robot)
{
    if (!logger->logging_active || !robot) return;

    uint32_t required = sizeof(LogRobotState);
    if (logger->buffer_pos + required > logger->buffer_size) return;

    LogRobotState entry;
    entry.hdr.type = LOG_TYPE_ROBOT_STATE;
    entry.hdr.timestamp_ms = g_timestamp_ms - logger->start_time_ms;
    entry.pos_x_mm = robot->pos_x_mm;
    entry.pos_y_mm = robot->pos_y_mm;
    entry.heading_deg = robot->heading_deg;
    entry.command = (uint8_t)robot->current_cmd;
    entry.obstacle_count = robot->obstacle_avoidances;

    memcpy(&logger->buffer[logger->buffer_pos], &entry, sizeof(LogRobotState));
    logger->buffer_pos += sizeof(LogRobotState);
    logger->total_entries++;
}

uint8_t* mission_logger_get_buffer(MissionLogger *logger, uint32_t *size)
{
    if (size) *size = logger->buffer_pos;
    return logger->buffer;
}

/**
 * Increment millisecond timestamp. Called from SysTick_Handler (1 kHz).
 */
void mission_logger_tick(void)
{
    g_timestamp_ms++;
}
