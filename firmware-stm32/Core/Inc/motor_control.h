/**
 * @file motor_control.h
 * @brief Continuous-rotation servo control via TIM2/TIM3 PWM
 *
 * Pin map for Nucleo-L476RG + Parallax BOE Shield:
 *   PA5 (Arduino D13) → TIM2_CH1 → BOE port 13 → LEFT servo
 *   PA6 (Arduino D12) → TIM3_CH1 → BOE port 12 → RIGHT servo
 *
 * PA5 is also the Nucleo's LD2 user LED — when PWM is running, LD2
 * brightens/dims with the left-servo pulse width. Free signal indicator
 * even when the BOE has no servo power.
 *
 * Output: 50 Hz, 1 µs resolution. Pulse range 1300..1700 µs
 * (Parallax #900-00008 continuous-rotation servos).
 */

#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <stdint.h>
#include "robot_navigation.h"

#define SERVO_STOP_US      1500u
#define SERVO_FULL_FWD_US  1300u   /* fastest "forward" direction */
#define SERVO_FULL_REV_US  1700u   /* fastest reverse direction  */

/** Initialise both timers + GPIO. Boots both servos at 1500 µs (stop). */
void motor_init(void);

/** Set raw pulse width (µs) for each wheel. Clamps to 1300..1700. */
void motor_set_pulse(uint16_t left_us, uint16_t right_us);

/** Both wheels to 1500 µs (stop). */
void motor_stop(void);

/** Translate a high-level RobotCommand into wheel pulses. */
void motor_apply_command(RobotCommand cmd);

/**
 * Blocking self-test: forward → stop → reverse → stop → pivot left → stop
 * → pivot right → stop. Each phase ~1.5-2 s. Uses HAL_Delay; intended to
 * be called once at startup BEFORE entering the main control loop.
 */
void motor_self_test(void);

/**
 * Simple open-loop demo: forward 5 s → pivot 180° (~1.5 s) → forward 3 s → stop.
 * Tune `pivot_180_ms` if your chassis under/over-rotates.
 */
void motor_simple_path(void);

#endif /* MOTOR_CONTROL_H */
