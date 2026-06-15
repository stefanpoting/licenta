/**
 * @file robot_navigation.h
 * @brief STM32 autonomous robot navigation (Bug algorithm)
 * 
 * Implements reactive obstacle avoidance:
 * - Analyzes LIDAR data in front, left, right zones
 * - Makes FORWARD/TURN_LEFT/TURN_RIGHT decisions
 * - Tracks robot position and heading
 */

#ifndef ROBOT_NAVIGATION_H
#define ROBOT_NAVIGATION_H

#include <stdint.h>
#include <stdbool.h>
#include "lidar_parser.h"

/* Navigation configuration */
#define ROBOT_SPEED_MM_S          100   /* Forward speed: ~100 mm/s (half-speed pulse) */
#define ROBOT_TURN_SPEED_DEG_S    90    /* Turn speed: 90 deg/s */
#define OBSTACLE_THRESHOLD_MM      1000  /* Front: turn if obstacle within 1 m */
#define SIDE_OBSTACLE_THRESHOLD_MM 500   /* Sides: turn if obstacle within 50 cm */

/* LiDAR angular offset to align sensor 0° with robot direction of motion.
 * Adjust this if the LiDAR is mounted rotated relative to the chassis.
 * Try 0, 90, 180, 270 and observe which orientation produces correct avoidance. */
#define LIDAR_ANGLE_OFFSET_DEG  180.0f

/* Detection zones in radians (M1C1 returns angle_rad in [0, 2π)) */
/* Note: In LIDAR convention, 0° = front, π/2 = left, π = back, 3π/2 = right */
#define PI_OVER_180            0.017453f  /* π/180 */
#define FRONT_ANGLE_MIN_RAD    (330.0f * PI_OVER_180)  /* 330° → 60° wide front cone */
#define FRONT_ANGLE_MAX_RAD    (30.0f * PI_OVER_180)
/* Front wraps around: angle >= 330° OR angle <= 30° */

#define LEFT_ANGLE_MIN_RAD     (31.0f * PI_OVER_180)
#define LEFT_ANGLE_MAX_RAD     (90.0f * PI_OVER_180)

#define RIGHT_ANGLE_MIN_RAD    (270.0f * PI_OVER_180)
#define RIGHT_ANGLE_MAX_RAD    (329.0f * PI_OVER_180)

/* Robot commands */
typedef enum {
    CMD_FORWARD = 0,
    CMD_TURN_LEFT,
    CMD_TURN_RIGHT,
    CMD_STOP
} RobotCommand;

/* Robot state */
typedef struct {
    float pos_x_mm;        /* Position X (mm) */
    float pos_y_mm;        /* Position Y (mm) */
    float heading_deg;     /* Heading 0-359° */
    
    RobotCommand current_cmd;
    RobotCommand prev_cmd;
    uint32_t cmd_count;    /* Command changes */
    
    uint32_t obstacle_avoidances;
    
    /* Distance tracking */
    int front_min_dist_mm;
    int left_min_dist_mm;
    int right_min_dist_mm;
} RobotState;

/**
 * Initialize robot navigation system
 */
void robot_nav_init(RobotState *robot);

/**
 * Process single LIDAR frame: update per-zone min distances only.
 * Does NOT decide the command. Call once per point.
 */
RobotCommand robot_nav_process_frame(RobotState *robot, LidarFrame *frame);

/**
 * Decide the command (FORWARD/TURN_LEFT/TURN_RIGHT) based on the
 * accumulated per-zone min distances. Call ONCE per control iteration,
 * after all points have been processed.
 */
RobotCommand robot_nav_decide(RobotState *robot);

/**
 * Update robot position based on command (dead reckoning)
 * dt_ms: time delta in milliseconds
 */
void robot_nav_update_position(RobotState *robot, uint32_t dt_ms);

/**
 * Reset distance tracking for new packet
 */
void robot_nav_reset_distances(RobotState *robot);


#endif /* ROBOT_NAVIGATION_H */
