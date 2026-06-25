/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f1xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */
#include "pid.h"

typedef struct {
    pid_controller_t pid_rf;
    pid_controller_t pid_rr;
    pid_controller_t pid_lf;
    pid_controller_t pid_lr;
    uint32_t last_loop_tick;
    int16_t cmd_rf;
    int16_t cmd_rr;
    int16_t cmd_lf;
    int16_t cmd_lr;
    int16_t actual_rf;
    int16_t actual_rr;
    int16_t actual_lf;
    int16_t actual_lr;
    uint8_t encoder_ok_r;
    uint8_t encoder_ok_l;
    float target_vx;
    float target_vy;
    float target_wz;
    float target_rpm_l;
    float target_rpm_r;
    float kin_kv;
    float kin_kw;
} car_control_t;

extern car_control_t car;
/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
