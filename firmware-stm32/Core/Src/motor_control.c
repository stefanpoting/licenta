/**
 * @file motor_control.c
 * @brief TIM2/TIM3 PWM servo control for the BOE Shield-Bot chassis.
 *
 * Timer math (Nucleo-L476RG, MSI 4 MHz, APB1 div=1):
 *   APB1 timer clock = 4 MHz
 *   Prescaler = 3  → 1 MHz (1 µs/tick)
 *   ARR       = 19999 → 20 ms period = 50 Hz
 */

#include "motor_control.h"
#include "stm32l4xx_hal.h"
#include <stdio.h>

static TIM_HandleTypeDef htim2;
static TIM_HandleTypeDef htim3;

static uint16_t clamp_pulse(uint16_t us)
{
    if (us < 1300u) return 1300u;
    if (us > 1700u) return 1700u;
    return us;
}

void motor_init(void)
{
    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_TIM3_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {0};
    gpio.Mode  = GPIO_MODE_AF_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;

    gpio.Pin       = GPIO_PIN_5;        /* D13 = LEFT servo */
    gpio.Alternate = GPIO_AF1_TIM2;
    HAL_GPIO_Init(GPIOA, &gpio);

    gpio.Pin       = GPIO_PIN_6;        /* D12 = RIGHT servo */
    gpio.Alternate = GPIO_AF2_TIM3;
    HAL_GPIO_Init(GPIOA, &gpio);

    htim2.Instance               = TIM2;
    htim2.Init.Prescaler         = 3u;
    htim2.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim2.Init.Period            = 19999u;
    htim2.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    HAL_TIM_PWM_Init(&htim2);

    htim3.Instance               = TIM3;
    htim3.Init.Prescaler         = 3u;
    htim3.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim3.Init.Period            = 19999u;
    htim3.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    HAL_TIM_PWM_Init(&htim3);

    TIM_OC_InitTypeDef oc = {0};
    oc.OCMode     = TIM_OCMODE_PWM1;
    oc.Pulse      = SERVO_STOP_US;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    HAL_TIM_PWM_ConfigChannel(&htim2, &oc, TIM_CHANNEL_1);
    HAL_TIM_PWM_ConfigChannel(&htim3, &oc, TIM_CHANNEL_1);

    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
}

void motor_set_pulse(uint16_t left_us, uint16_t right_us)
{
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, clamp_pulse(left_us));
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, clamp_pulse(right_us));
}

void motor_stop(void)
{
    motor_set_pulse(SERVO_STOP_US, SERVO_STOP_US);
}

void motor_apply_command(RobotCommand cmd)
{
    /* Both servos mounted in parallel orientation on this chassis:
     * pulse 1700us = both wheels rotate the same way → robot moves forward.
     * pulse 1300us = both wheels rotate the same way → robot moves backward. */
    /* On this chassis the "front" face is mounted opposite to the LiDAR direction.
     * To make the robot drive toward LiDAR-front (where obstacle detection works),
     * CMD_FORWARD sends pulses that physically drive the chassis "backward".
     * Turn commands keep their conventional pivot direction. */
    /* Half-speed forward gives navigation more reaction time. Turns at full
     * speed so they complete the rotation quickly. */
    switch (cmd) {
        case CMD_FORWARD:
            motor_set_pulse(1600u, 1400u);   /* ~50% speed, both wheels forward */
            break;
        case CMD_TURN_LEFT:
            motor_set_pulse(1500u, 1300u);   /* arc left, full speed */
            break;
        case CMD_TURN_RIGHT:
            motor_set_pulse(1700u, 1500u);   /* arc right, full speed */
            break;
        case CMD_STOP:
        default:
            motor_stop();
            break;
    }
}

void motor_simple_path(void)
{
    /* SERVO ISOLATION TEST — drives only one servo at a time */
    printf("[TEST] LEFT only, FWD pulse (1300us) for 3s\n");
    motor_set_pulse(1300u, 1500u);
    HAL_Delay(3000);

    printf("[TEST] BOTH stop for 1s\n");
    motor_set_pulse(1500u, 1500u);
    HAL_Delay(1000);

    printf("[TEST] RIGHT only, REV pulse (1700us) for 3s\n");
    motor_set_pulse(1500u, 1700u);
    HAL_Delay(3000);

    printf("[TEST] BOTH stop for 1s\n");
    motor_set_pulse(1500u, 1500u);
    HAL_Delay(1000);

    printf("[TEST] RIGHT only, FWD pulse (1300us) for 3s\n");
    motor_set_pulse(1500u, 1300u);
    HAL_Delay(3000);

    printf("[TEST] DONE — both stopped\n");
    motor_stop();
}
