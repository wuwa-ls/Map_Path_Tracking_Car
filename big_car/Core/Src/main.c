/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "motor_driver.h"
#include "pid.h"
// #include "jy91.h"  // JY91 gyroscope removed from hardware
#include "vofa.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// motor control parameters
#define CAR_CONTROL_PERIOD_MS      5
#define CAR_DT_MIN                 0.01f
#define CAR_DT_DEFAULT             0.2f
#define CAR_INIT_DELAY_MS          500
// pid parameters - shared limits
#define CAR_PID_INTEGRAL_LIMIT     500.0f
#define CAR_PID_OUTPUT_LIMIT       3000.0f
#define CAR_PID_OUTPUT_LIMIT_NEG   800.0f
#define CAR_PID_ERROR_THRESHOLD    0.7f
// pid parameters - per wheel gains
#define CAR_PID_RF_KP              1.09f
#define CAR_PID_RF_KI              0.95f
#define CAR_PID_RF_KD              0.01f
#define CAR_PID_RR_KP              1.09f
#define CAR_PID_RR_KI              0.95f
#define CAR_PID_RR_KD              0.01f
#define CAR_PID_LF_KP              1.09f
#define CAR_PID_LF_KI              1.00f
#define CAR_PID_LF_KD              0.00f
#define CAR_PID_LR_KP              1.09f
#define CAR_PID_LR_KI              0.95f
#define CAR_PID_LR_KD              0.01f
// kinematics parameters — computed from real measurements
// r = 0.25m (wheel diameter 50cm),  d = 1.6m (track width 160cm)
// K_V = 60/(2*pi*r)   = 60/(2*pi*0.25) = 38.2   maps m/s → RPM
// K_W = 60*d/(4*pi*r) = 60*1.6/(4*pi*0.25) = 30.6  maps rad/s → RPM diff
#define CAR_KIN_KV_DEFAULT          38.2f
#define CAR_KIN_KW_DEFAULT          30.6f
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
car_control_t car;
static vofa_t vofa;
// static jy91_t jy91;  // JY91 gyroscope removed from hardware
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void car_init(car_control_t *car);
static void car_control_loop(car_control_t *car);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_USART3_UART_Init();
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */
  HAL_Delay(CAR_INIT_DELAY_MS);
  car_init(&car);
  HAL_TIM_Base_Start_IT(&htim1);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    car_control_loop(&car);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    HAL_Delay(CAR_CONTROL_PERIOD_MS);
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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
/* initialize car control: motor driver, 4 pids, vofa */
static void car_init(car_control_t *car)
{
    motor_init();

    /* startup: verify both drivers are fault-free and in speed mode.
     * MXES drivers may latch faults during power-up if configured too early.
     * Read fault → reset → verify → retry. */
    {
        uint8_t addrs[2] = { DRIVER_ADDR_RIGHT, DRIVER_ADDR_LEFT };
        for (int d = 0; d < 2; d++) {
            uint8_t addr = addrs[d];
            uint16_t fault;

            for (int attempt = 0; attempt < 5; attempt++) {
                /* read fault code */
                if (!motor_get_fault_code(addr, &fault)) {
                    HAL_Delay(100);  /* modbus failed → wait, retry */
                    continue;
                }
                if (fault == 0) break;  /* clean */

                /* fault non-zero → reset */
                motor_reset_fault(addr);
                HAL_Delay(100);  /* let driver settle after reset */
            }
        }
    }

//    jy91_init(&jy91);

    pid_init(&car->pid_rf, CAR_PID_RF_KP, CAR_PID_RF_KI, CAR_PID_RF_KD,
             CAR_PID_INTEGRAL_LIMIT, CAR_PID_OUTPUT_LIMIT,
             CAR_PID_OUTPUT_LIMIT_NEG, CAR_PID_ERROR_THRESHOLD);
    pid_init(&car->pid_rr, CAR_PID_RR_KP, CAR_PID_RR_KI, CAR_PID_RR_KD,
             CAR_PID_INTEGRAL_LIMIT, CAR_PID_OUTPUT_LIMIT,
             CAR_PID_OUTPUT_LIMIT_NEG, CAR_PID_ERROR_THRESHOLD);
    pid_init(&car->pid_lf, CAR_PID_LF_KP, CAR_PID_LF_KI, CAR_PID_LF_KD,
             CAR_PID_INTEGRAL_LIMIT, CAR_PID_OUTPUT_LIMIT,
             CAR_PID_OUTPUT_LIMIT_NEG, CAR_PID_ERROR_THRESHOLD);
    pid_init(&car->pid_lr, CAR_PID_LR_KP, CAR_PID_LR_KI, CAR_PID_LR_KD,
             CAR_PID_INTEGRAL_LIMIT, CAR_PID_OUTPUT_LIMIT,
             CAR_PID_OUTPUT_LIMIT_NEG, CAR_PID_ERROR_THRESHOLD);

    car->target_vx = 0.0f;
    car->target_vy = 0.0f;
    car->target_wz = 0.0f;
    car->target_rpm_l = 0.0f;
    car->target_rpm_r = 0.0f;
    car->kin_kv = CAR_KIN_KV_DEFAULT;
    car->kin_kw = CAR_KIN_KW_DEFAULT;
    car->last_loop_tick = HAL_GetTick();

    pid_controller_t *pid_list[4] = {
        &car->pid_rf, &car->pid_rr, &car->pid_lf, &car->pid_lr
    };
    vofa_init(&vofa, pid_list, 4, &car->target_rpm_l, &car->target_rpm_r,
              &car->kin_kv, &car->kin_kw);
}

/*
 * Convert PC speed commands (vx m/s, wz rad/s) to left/right RPM targets.
 * Uses tunable gains — no physical measurement of track width or wheel radius.
 *   rpm_left  = K_V * vx - K_W * wz
 *   rpm_right = K_V * vx + K_W * wz
 */
static void car_kinematics_update(car_control_t *car)
{
    float rpm_forward = car->kin_kv * car->target_vx;
    float rpm_diff    = car->kin_kw * car->target_wz;
    car->target_rpm_l = rpm_forward - rpm_diff;
    car->target_rpm_r = rpm_forward + rpm_diff;
}

/*
 * Main car control loop — 4-phase (left+right).
 * Phase ordering: left read → left write → right read → right write.
 * Right-wheel direction is corrected via negation on read and write.
 */
static void car_control_loop(car_control_t *car)
{
    static uint8_t phase = 0;
    static uint32_t right_last_tick = 0;
    static uint32_t left_last_tick = 0;

    vofa_poll(&vofa);

    uint8_t got_cmd = vofa_has_speed_cmd();
    if (got_cmd)
    {
        vofa_get_speed_cmd(&car->target_vx, &car->target_vy, &car->target_wz);
        pid_reset(&car->pid_rf);
        pid_reset(&car->pid_rr);
        pid_reset(&car->pid_lf);
        pid_reset(&car->pid_lr);
        vofa_clear_speed_cmd();
    }

    /* Always sync target_rpm from current vx/wz (two multiplies, essentially free).
     * This also covers manual assignment of target_vx/wz for testing. */
    car_kinematics_update(car);

    if (got_cmd)
    {
        vofa_printf("OK vx=%.1f wz=%.1f L=%.1f R=%.1f\n",
            car->target_vx, car->target_wz,
            car->target_rpm_l, car->target_rpm_r);
    }

    switch (phase)
    {
        case 0: /* read left + compute left PIDs */
        {
            uint32_t now = HAL_GetTick();
            float left_dt = (float)(now - left_last_tick) / 1000.0f;
            if (left_dt < CAR_DT_MIN) left_dt = CAR_DT_DEFAULT;
            left_last_tick = now;

            car->encoder_ok_l = motor_read_speed(DRIVER_ADDR_LEFT, &car->actual_lf, &car->actual_lr);
            if (!car->encoder_ok_l)
            {
                car->encoder_ok_l = motor_read_speed(DRIVER_ADDR_LEFT, &car->actual_lf, &car->actual_lr);
            }
            if (car->encoder_ok_l)
            {
                /* negate left-side actual: motor positive ≠ physical forward */
                car->actual_lf = -(car->actual_lf);
                car->actual_lr = -(car->actual_lr);
                float tgt_lf = car->target_rpm_l;
                float tgt_lr = car->target_rpm_l;
                float err_lf = tgt_lf - (float)car->actual_lf;
                float err_lr = tgt_lr - (float)car->actual_lr;
                float out_lf = pid_compute(&car->pid_lf, 0.0f, -err_lf, left_dt);
                float out_lr = pid_compute(&car->pid_lr, 0.0f, -err_lr, left_dt);
                car->cmd_lf = (int16_t)(tgt_lf + out_lf);
                car->cmd_lr = (int16_t)(tgt_lr + out_lr);
            }
            break;
        }
        case 1: /* write left */
            /* negate left-side cmd: motor positive ≠ physical forward */
            if (!motor_set_speed_both(DRIVER_ADDR_LEFT, -car->cmd_lf, -car->cmd_lr)) {
                motor_reset_fault(DRIVER_ADDR_LEFT);
            }
            break;
        case 2: /* read right + compute right PIDs */
        {
            uint32_t now = HAL_GetTick();
            float right_dt = (float)(now - right_last_tick) / 1000.0f;
            if (right_dt < CAR_DT_MIN) right_dt = CAR_DT_DEFAULT;
            right_last_tick = now;

            car->encoder_ok_r = motor_read_speed(DRIVER_ADDR_RIGHT, &car->actual_rf, &car->actual_rr);
            if (!car->encoder_ok_r)
            {
                car->encoder_ok_r = motor_read_speed(DRIVER_ADDR_RIGHT, &car->actual_rf, &car->actual_rr);
            }
            if (car->encoder_ok_r)
            {
                /* negate right-side actual: motor positive ≠ physical forward */
                car->actual_rf = -(car->actual_rf);
                car->actual_rr = -(car->actual_rr);
                float tgt_rf = car->target_rpm_r;
                float tgt_rr = car->target_rpm_r;
                float err_rf = tgt_rf - (float)car->actual_rf;
                float err_rr = tgt_rr - (float)car->actual_rr;
                float out_rf = pid_compute(&car->pid_rf, 0.0f, -err_rf, right_dt);
                float out_rr = pid_compute(&car->pid_rr, 0.0f, -err_rr, right_dt);
                car->cmd_rf = (int16_t)(tgt_rf + out_rf);
                car->cmd_rr = (int16_t)(tgt_rr + out_rr);
            }
            break;
        }
        case 3: /* write right */
            /* negate right-side cmd: motor positive ≠ physical forward */
            motor_set_speed_both(DRIVER_ADDR_RIGHT, -car->cmd_rf, -car->cmd_rr);
            break;
    }
    phase = (phase + 1) % 4;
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
