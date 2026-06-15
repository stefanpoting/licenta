/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body - STM32L476 with M1C1 LIDAR
 *
 * INTEGRATION OF:
 * - lidar_parser: M1C1 format packet parsing
 * - robot_navigation: Bug algorithm obstacle avoidance
 * - mission_logger: Binary data logging to RAM
 ******************************************************************************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include "lidar_parser.h"
#include "robot_navigation.h"
#include "mission_logger.h"
#include "mission_stream.h"
#include "motor_control.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_usart1_rx;

/* USER CODE BEGIN PV */
/* LIDAR parser state */
LidarParser g_lidar_parser;

/* Robot navigation state */
RobotState g_robot_state;

/* Mission logger state */
MissionLogger g_mission_logger;

/* External timestamp from mission_logger.c */
extern uint32_t g_timestamp_ms;

/* Control loop timing */
volatile uint32_t g_systick_count = 0;
static uint32_t g_loop_tick = 0;
static const uint32_t LOOP_PERIOD_MS = 50;  /* 20 Hz */

/* DMA diagnostic counter — incremented in HAL callbacks */
volatile uint32_t g_dma_callbacks = 0;
volatile uint32_t g_uart_errors = 0;

/* g_systick_count is incremented by SysTick_Handler (once per ms).
 * Must be volatile — written in ISR, read in main loop. */

/* For development/testing */
#define USE_SYNTHETIC_DATA 0  /* Change to 0 for real LIDAR */

/* Motor self-test mode:
 *   0 = skip test, run normal LIDAR-driven navigation immediately
 *   1 = run motor self-test on boot, then halt (loop forever, motors stopped)
 *   2 = run motor self-test on boot, then continue to LIDAR navigation
 * Use 1 to verify chassis motion in isolation. Switch to 0 once the chassis
 * is calibrated and you want autonomous behaviour. */
#define MOTOR_TEST_MODE 0

/* Print individual LiDAR points + ring buffer state every loop iteration.
 * Useful for confirming data flows from DMA → parser → ring → main.
 * Set to 0 once data flow is confirmed. */
#define LIDAR_VERBOSE_DEBUG 0

/* LIDAR RX buffer */
#define LIDAR_RX_BUF_SIZE 256
uint8_t lidar_rx_buf[LIDAR_RX_BUF_SIZE];
uint8_t g_logger_buffer[32768];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void system_init_lidar_modules(void)
{
    /* Allocate buffer for mission logger */

    /* Initialize LIDAR parser */
    lidar_parser_init(&g_lidar_parser);
    printf("LIDAR Parser initialized\n");

    /* Initialize robot state */
    robot_nav_init(&g_robot_state);
    printf("Robot Navigation initialized\n");

    /* Initialize mission logger with buffer */
    mission_logger_init(&g_mission_logger, g_logger_buffer, sizeof(g_logger_buffer));
    printf("Mission Logger initialized (32768 bytes)\n");

    /* Initialize real-time streaming to Python visualizer.
     * Set to true ONLY when running the Python visualizer on UART2.
     * Leave false while debugging in PuTTY — the binary stream overflows
     * UART2 (115200 baud is too slow for 5000 pts/sec) and clobbers printf. */
    mission_stream_init(false);
    printf("Mission Streaming initialized (disabled for PuTTY)\n");

    /* Start mission logging */
    mission_logger_start(&g_mission_logger);
    printf("Mission logging started\n");

    /* Servo PWM (TIM2_CH1=PA5/D13 left, TIM3_CH1=PA6/D12 right). Boots at 1500/1500 (stop). */
    motor_init();
    printf("Motor Control initialized (PWM 50Hz, both servos at stop)\n");
}

void main_control_loop(void)
{
    /* Reset zone distances only every 4 iterations (200 ms = ~1 LiDAR rotation).
     * This accumulates points from a full sensor revolution before reacting,
     * so transient obstacles in not-yet-scanned sectors aren't missed. */
    static uint8_t reset_counter = 0;
    if (++reset_counter >= 4) {
        robot_nav_reset_distances(&g_robot_state);
        reset_counter = 0;
    }

    if (USE_SYNTHETIC_DATA) {
        lidar_parser_generate_synthetic_packet(&g_lidar_parser, g_loop_tick);
    }

    /* --- Step 2: Extract all available points from current packet --- */

    LidarFrame* frame;
    uint16_t points_processed = 0;
#if LIDAR_VERBOSE_DEBUG
    uint8_t print_sample_count = 0;  /* print first 3 points per loop */
#endif

    while ((frame = lidar_parser_get_next_point(&g_lidar_parser)) != NULL)
    {
        /* Each packet contains multiple samples (e.g., 40 samples per packet) */

#if LIDAR_VERBOSE_DEBUG
        if (print_sample_count < 3) {
            printf("  pt: ang=%.1fdeg dist=%umm\n",
                   frame->angle_rad * 180.0f / 3.14159265f,
                   (unsigned)frame->distance_mm);
            print_sample_count++;
        }
#endif

        /* --- Process this point through navigation --- */
        robot_nav_process_frame(&g_robot_state, frame);

        /* --- Log each LIDAR point --- */
        /* Note: mission_logger expects angle_deg, so convert from radians */
        static uint32_t lidar_log_counter = 0;
        /* Convert angle once for use in logging and streaming */
        float angle_deg = frame->angle_rad * 180.0f / 3.14159265f;

        if (lidar_log_counter++ % 4 == 0)
        {
            mission_logger_lidar_frame(&g_mission_logger,
                                       angle_deg,
                                       frame->distance_mm);
        }

        /* --- Stream LIDAR point for real-time visualization --- */
        mission_stream_lidar_point(angle_deg, frame->distance_mm, g_timestamp_ms);
        points_processed++;
    }

    /* --- Heartbeat: always print once per second, before any branching --- */
    if (g_loop_tick % 20 == 0)
    {
        uint32_t total_frames, errors;
        lidar_parser_get_stats(&g_lidar_parser, &total_frames, &errors);
        printf("[HB] tick=%lu pts_loop=%u frames=%lu err=%lu dma_cb=%lu ndtr=%lu\n",
               g_loop_tick, points_processed,
               total_frames, errors, g_dma_callbacks,
               (unsigned long)DMA1_Channel5->CNDTR);
    }

    /* --- Step 3: Decide command ONCE based on full scan, then drive motors --- */

    static uint16_t no_data_loops = 0;
    if (points_processed > 0)
    {
        no_data_loops = 0;

        /* Decide command from accumulated per-zone min distances */
        robot_nav_decide(&g_robot_state);

        robot_nav_update_position(&g_robot_state, LOOP_PERIOD_MS);
        motor_apply_command(g_robot_state.current_cmd);

        /* Once per second: print zone distances + chosen command */
        if (g_loop_tick % 20 == 0)
        {
            const char *cmd_name = "?";
            switch (g_robot_state.current_cmd) {
                case CMD_FORWARD:    cmd_name = "FWD";   break;
                case CMD_TURN_LEFT:  cmd_name = "LEFT";  break;
                case CMD_TURN_RIGHT: cmd_name = "RIGHT"; break;
                case CMD_STOP:       cmd_name = "STOP";  break;
            }
            printf("F=%d L=%d R=%d pts=%u | CMD=%s\n",
                   g_robot_state.front_min_dist_mm,
                   g_robot_state.left_min_dist_mm,
                   g_robot_state.right_min_dist_mm,
                   points_processed, cmd_name);
        }
    }
    else if (++no_data_loops > 5)   /* >250 ms without LIDAR data → safety stop */
    {
        motor_stop();
    }

    /* --- Step 5: Log robot state + print stats once per second --- */

#if LIDAR_VERBOSE_DEBUG
    if (g_loop_tick % 10 == 0)  /* every 500 ms */
    {
        uint32_t total_frames, errors;
        lidar_parser_get_stats(&g_lidar_parser, &total_frames, &errors);
        uint16_t ring_pending = (uint16_t)((g_lidar_parser.ring_write - g_lidar_parser.ring_read) & LIDAR_RING_MASK);
        uint32_t dma_ndtr = DMA1_Channel5->CNDTR;  /* counts DOWN as DMA moves bytes */

        printf("--- t=%lums ---\n", HAL_GetTick());
        printf("dma_cb=%lu ndtr=%lu | frames=%lu err=%lu | pts=%u ring=%u\n",
               g_dma_callbacks, dma_ndtr,
               total_frames, errors,
               points_processed, ring_pending);
        printf("buf[0..15]: %02X %02X %02X %02X %02X %02X %02X %02X"
               " %02X %02X %02X %02X %02X %02X %02X %02X\n",
               lidar_rx_buf[0],  lidar_rx_buf[1],  lidar_rx_buf[2],  lidar_rx_buf[3],
               lidar_rx_buf[4],  lidar_rx_buf[5],  lidar_rx_buf[6],  lidar_rx_buf[7],
               lidar_rx_buf[8],  lidar_rx_buf[9],  lidar_rx_buf[10], lidar_rx_buf[11],
               lidar_rx_buf[12], lidar_rx_buf[13], lidar_rx_buf[14], lidar_rx_buf[15]);
    }
#else
    if (g_loop_tick % 20 == 0 && points_processed > 0)  /* Every 1 second */
    {
        mission_logger_robot_state(&g_mission_logger, &g_robot_state);

        /* --- Stream robot state for real-time visualization --- */
        mission_stream_robot_state(&g_robot_state, g_timestamp_ms);

        uint32_t total_frames, errors;
        lidar_parser_get_stats(&g_lidar_parser, &total_frames, &errors);
        printf("Packets=%lu Errors=%lu | Points=%u | Pos=(%.0f,%.0f) Heading=%.1f°\n",
               total_frames, errors,
               points_processed,
               g_robot_state.pos_x_mm, g_robot_state.pos_y_mm,
               g_robot_state.heading_deg);
    }
#endif

    g_loop_tick++;
}

bool system_tick_50ms(void)
{
    /* g_systick_count is already incremented by SysTick_Handler every 1 ms.
     * Don't touch it here — just poll and reset when 50 ms have elapsed. */
    if (g_systick_count >= 50)
    {
        g_systick_count = 0;
        return true;
    }
    return false;
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */

  /* USER CODE BEGIN 2 */
  printf("BOOT OK\n");
  printf("LiDAR AUTONOMOUS NAVIGATION SYSTEM\n");

  /* Initialize LIDAR modules */
  system_init_lidar_modules();

  /* Clear UART1 error flags and flush stale data, then start DMA immediately
   * so we don't drop bytes that are already arriving from the LIDAR. */
  __HAL_UART_CLEAR_FLAG(&huart1, UART_CLEAR_OREF | UART_CLEAR_FEF |
                                  UART_CLEAR_NEF  | UART_CLEAR_PEF);
  USART1->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
  volatile uint32_t dummy = USART1->RDR;
  (void)dummy;

  /* Start UART1 DMA for LIDAR RX */
  HAL_StatusTypeDef dma_status = HAL_UART_Receive_DMA(&huart1, lidar_rx_buf, LIDAR_RX_BUF_SIZE);
  printf("DMA_START=%d\n", (int)dma_status);
  HAL_Delay(100);
  printf("[POST-DMA] still alive, MOTOR_TEST_MODE=%d\n", MOTOR_TEST_MODE);
  HAL_Delay(100);

  /* Optional motor self-test before entering the main control loop.
   * MOTOR_TEST_MODE: 0=skip, 1=run path demo + halt, 2=run path demo + continue. */
  if (MOTOR_TEST_MODE != 0)
  {
      motor_simple_path();   /* forward 5 s → pivot 180° → forward 3 s → stop */
      if (MOTOR_TEST_MODE == 1)
      {
          printf("[MOTOR_TEST] HALT — set MOTOR_TEST_MODE=0 to enable LIDAR navigation\n");
          while (1) { HAL_Delay(1000); }
      }
  }

  /* USER CODE END 2 */

  printf("ENTERING MAIN LOOP\n");
  uint32_t debug_counter = 0;

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* Forced print every 200000 iterations — independent of SysTick.
     * If this never appears, the CPU is hung in HardFault or similar. */
    if (++debug_counter >= 200000)
    {
        debug_counter = 0;
        printf("[ALIVE] systick=%lu tick=%lums\n",
               (unsigned long)g_systick_count, HAL_GetTick());
    }

    /* USART1 ORE recovery */
    if (USART1->ISR & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE))
    {
        USART1->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
        g_uart_errors++;
    }

    /* 50ms control loop */
    if (system_tick_50ms())
    {
        main_control_loop();
    }

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = 0;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_MSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 153600;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel5_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel5_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /*Configure GPIO pin : PA5 */
  GPIO_InitStruct.Pin = GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF1_TIM2;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PA6 */
  GPIO_InitStruct.Pin = GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF2_TIM3;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
int _write(int file, char *ptr, int len)
{
    HAL_UART_Transmit(&huart2, (uint8_t*)ptr, len, HAL_MAX_DELAY);
    return len;
}

/**
 * DMA circular buffer callbacks for USART1 (LIDAR RX).
 *
 * LIDAR_RX_BUF_SIZE = 256 bytes, circular DMA.
 * Half callback  → first  128 bytes ready (indices   0..127)
 * Full callback  → second 128 bytes ready (indices 128..255)
 *
 * Each byte is fed to lidar_parser_feed_byte() which accumulates AA 55
 * frames and pushes decoded points into the lock-free ring buffer.
 */
void HAL_UART_RxHalfCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        g_dma_callbacks++;
        for (uint16_t i = 0; i < LIDAR_RX_BUF_SIZE / 2; i++)
        {
            lidar_parser_feed_byte(&g_lidar_parser, lidar_rx_buf[i]);
        }
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        g_dma_callbacks++;
        for (uint16_t i = LIDAR_RX_BUF_SIZE / 2; i < LIDAR_RX_BUF_SIZE; i++)
        {
            lidar_parser_feed_byte(&g_lidar_parser, lidar_rx_buf[i]);
        }
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        g_uart_errors++;
        /* Clear all error flags */
        __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF | UART_CLEAR_FEF |
                                      UART_CLEAR_NEF  | UART_CLEAR_PEF);
        /* Restart DMA — the HAL aborts it on error */
        HAL_UART_Receive_DMA(huart, lidar_rx_buf, LIDAR_RX_BUF_SIZE);
    }
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
