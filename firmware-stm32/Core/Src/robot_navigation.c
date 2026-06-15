/**
 * @file robot_navigation.c
 * @brief Robot navigation implementation (Bug algorithm)
 */

#include "robot_navigation.h"
#include <math.h>
#include <string.h>
#include <stdio.h>

void robot_nav_init(RobotState *robot)
{
    robot->pos_x_mm = 0.0f;
    robot->pos_y_mm = 0.0f;
    robot->heading_deg = 0.0f;
    robot->current_cmd = CMD_FORWARD;
    robot->prev_cmd = -1;
    robot->cmd_count = 0;
    robot->obstacle_avoidances = 0;
    robot->front_min_dist_mm = 999999;
    robot->left_min_dist_mm = 999999;
    robot->right_min_dist_mm = 999999;
}


void robot_nav_reset_distances(RobotState *robot)
{
    robot->front_min_dist_mm = 999999;
    robot->left_min_dist_mm = 999999;
    robot->right_min_dist_mm = 999999;
}

static bool is_angle_in_zone(float angle_rad, float min_angle_rad, float max_angle_rad)
{
    /* Handle wrap-around for FRONT zone (340-20° = 5.934-0.349 rad with wraparound) */
    if (min_angle_rad > max_angle_rad)  /* Wraparound case */
    {
        return (angle_rad >= min_angle_rad) || (angle_rad <= max_angle_rad);
    }
    /* Normal case: angle between min and max */
    return (angle_rad >= min_angle_rad) && (angle_rad <= max_angle_rad);
}

RobotCommand robot_nav_process_frame(RobotState *robot, LidarFrame *frame)
{
    if (!frame || !frame->valid) return robot->current_cmd;

    /* Apply LiDAR mounting offset and normalize to [0, 2π). */
    float angle = frame->angle_rad + (LIDAR_ANGLE_OFFSET_DEG * PI_OVER_180);
    while (angle >= 6.28318f) angle -= 6.28318f;
    while (angle < 0.0f)      angle += 6.28318f;

    uint16_t distance = frame->distance_mm;

    /* Only update min distances per zone — DO NOT decide yet.
     * Decision is taken once after all points have been processed. */
    if (is_angle_in_zone(angle, FRONT_ANGLE_MIN_RAD, FRONT_ANGLE_MAX_RAD))
    {
        if (distance < robot->front_min_dist_mm)
            robot->front_min_dist_mm = distance;
    }
    else if (is_angle_in_zone(angle, LEFT_ANGLE_MIN_RAD, LEFT_ANGLE_MAX_RAD))
    {
        if (distance < robot->left_min_dist_mm)
            robot->left_min_dist_mm = distance;
    }
    else if (is_angle_in_zone(angle, RIGHT_ANGLE_MIN_RAD, RIGHT_ANGLE_MAX_RAD))
    {
        if (distance < robot->right_min_dist_mm)
            robot->right_min_dist_mm = distance;
    }

    return robot->current_cmd;
}

RobotCommand robot_nav_decide(RobotState *robot)
{
    /* State machine with hysteresis to avoid wall-bumping. */
    static uint8_t turn_hold = 0;
    static bool    in_avoidance = false;

    /* Temporal "stickiness" for each zone — keep a zone marked blocked for
     * N iterations after the last close detection, even if subsequent scans
     * miss the obstacle (handles thin/transparent/angled targets). */
    static uint8_t front_sticky = 0;
    static uint8_t left_sticky  = 0;
    static uint8_t right_sticky = 0;
    const uint8_t STICKY_TICKS = 12;   /* 12 × 50 ms = 600 ms memory */

    /* Hysteresis thresholds: enter avoidance at 1000mm, exit only above 1400mm. */
    const int FRONT_CLEAR_MM = 1400;

    /* Update sticky counters from this iteration's raw measurements. */
    if (robot->front_min_dist_mm < OBSTACLE_THRESHOLD_MM)      front_sticky = STICKY_TICKS;
    else if (front_sticky > 0)                                 front_sticky--;
    if (robot->left_min_dist_mm  < SIDE_OBSTACLE_THRESHOLD_MM) left_sticky  = STICKY_TICKS;
    else if (left_sticky > 0)                                  left_sticky--;
    if (robot->right_min_dist_mm < SIDE_OBSTACLE_THRESHOLD_MM) right_sticky = STICKY_TICKS;
    else if (right_sticky > 0)                                 right_sticky--;

    bool front_blocked = (front_sticky > 0);
    bool left_close    = (left_sticky  > 0);
    bool right_close   = (right_sticky > 0);
    bool front_clear   = (robot->front_min_dist_mm > FRONT_CLEAR_MM) && (front_sticky == 0);

    if (in_avoidance)
    {
        /* Stay in avoidance until the front is REALLY clear (hysteresis). */
        if (turn_hold > 0)
        {
            turn_hold--;
            return robot->current_cmd;
        }
        if (front_clear && !left_close && !right_close)
        {
            in_avoidance = false;
            robot->current_cmd = CMD_FORWARD;
        }
        else
        {
            /* Keep turning toward more open side, refresh hold counter. */
            if (robot->left_min_dist_mm > robot->right_min_dist_mm)
                robot->current_cmd = CMD_TURN_LEFT;
            else
                robot->current_cmd = CMD_TURN_RIGHT;
            turn_hold = 20;          /* 1 s of continued pivot */
        }
    }
    else
    {
        /* Normal forward; enter avoidance on any close obstacle. */
        if (!front_blocked && !left_close && !right_close)
        {
            robot->current_cmd = CMD_FORWARD;
        }
        else
        {
            in_avoidance = true;
            if (robot->left_min_dist_mm > robot->right_min_dist_mm)
                robot->current_cmd = CMD_TURN_LEFT;
            else
                robot->current_cmd = CMD_TURN_RIGHT;
            turn_hold = 20;          /* 1 s initial pivot */
            robot->obstacle_avoidances++;
        }
    }

    if (robot->current_cmd != robot->prev_cmd)
    {
        robot->cmd_count++;
        robot->prev_cmd = robot->current_cmd;
    }

    return robot->current_cmd;
}

void robot_nav_update_position(RobotState *robot, uint32_t dt_ms)
{
    float dt_sec = dt_ms / 1000.0f;
    
    switch (robot->current_cmd)
    {
        case CMD_FORWARD:
        {
            /* Update position based on heading */
            float rad = (robot->heading_deg * 3.14159f) / 180.0f;
            float distance_mm = ROBOT_SPEED_MM_S * dt_sec;
            
            robot->pos_x_mm += distance_mm * cosf(rad);
            robot->pos_y_mm += distance_mm * sinf(rad);
            break;
        }
        
        case CMD_TURN_LEFT:
        {
            /* Rotate counter-clockwise */
            float angle_change = ROBOT_TURN_SPEED_DEG_S * dt_sec;
            robot->heading_deg += angle_change;
            if (robot->heading_deg >= 360.0f)
                robot->heading_deg -= 360.0f;
            break;
        }
        
        case CMD_TURN_RIGHT:
        {
            /* Rotate clockwise */
            float angle_change = ROBOT_TURN_SPEED_DEG_S * dt_sec;
            robot->heading_deg -= angle_change;
            if (robot->heading_deg < 0.0f)
                robot->heading_deg += 360.0f;
            break;
        }
        
        case CMD_STOP:
        default:
            break;
    }
}
