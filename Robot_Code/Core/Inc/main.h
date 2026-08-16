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
#include "stm32f7xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdint.h>
#include "cmsis_os.h"
/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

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
#define USER_Btn_Pin GPIO_PIN_13
#define USER_Btn_GPIO_Port GPIOC
#define USER_Btn_EXTI_IRQn EXTI15_10_IRQn
#define MCO_Pin GPIO_PIN_0
#define MCO_GPIO_Port GPIOH
#define LD1_Pin GPIO_PIN_0
#define LD1_GPIO_Port GPIOB
#define LD3_Pin GPIO_PIN_14
#define LD3_GPIO_Port GPIOB
#define USB_OverCurrent_Pin GPIO_PIN_7
#define USB_OverCurrent_GPIO_Port GPIOG
#define SD_CS_Pin GPIO_PIN_7
#define SD_CS_GPIO_Port GPIOC
#define TMS_Pin GPIO_PIN_13
#define TMS_GPIO_Port GPIOA
#define TCK_Pin GPIO_PIN_14
#define TCK_GPIO_Port GPIOA
#define LD2_Pin GPIO_PIN_7
#define LD2_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */
// -------------------------------------------------------------
// 1. EXACT PACKET STRUCTURE MATCHING THE ESP32
// -------------------------------------------------------------
#pragma pack(push, 1) // Force STM32 compiler NOT to pad bytes
// Updated for CAN reception

/* --- PS4 Button Bitmasks --- */
//typedef enum {
//    PS4_BTN_CROSS    = 0x0001,
//    PS4_BTN_CIRCLE   = 0x0002,
//    PS4_BTN_SQUARE   = 0x0004,
//    PS4_BTN_TRIANGLE = 0x0008,
//    PS4_BTN_L1       = 0x0010, // Added based on your previous IDLE code
//    PS4_BTN_R1       = 0x0020,
//    PS4_BTN_L2       = 0x0040, // Shifted to prevent overlap with Square
//    PS4_BTN_R2       = 0x0080  // Shifted to prevent overlap with Triangle
//} PS4_ButtonMask_t;

///* --- PS4 D-Pad Values --- */
//typedef enum {
//    PS4_DPAD_NONE    = 0x00,
//    PS4_DPAD_UP      = 0x01,
//    PS4_DPAD_DOWN    = 0x02,
//    PS4_DPAD_RIGHT   = 0x03,
//    PS4_DPAD_LEFT    = 0x08
//} PS4_DPad_t;


typedef struct {
    int16_t left_x;
    int16_t left_y;
    int16_t right_x;
    int16_t right_y;
    int16_t l2_trigger;
    int16_t r2_trigger;
    uint16_t buttons;
    uint8_t dpad;
} PS4_DataPacket;

#pragma pack(pop)
extern osMessageQueueId_t cmdMailBoxHandle;

// The clean physical targets sent to the controller
typedef struct {
    float target_velocity; // m/s (or normalized -1.0 to 1.0)
    float target_yaw_rate; // rad/s
    float target_height;   // mm or cm
} RobotSetpoint_t;

// Extern the mailbox you will create in CubeMX
extern osMessageQueueId_t setpointMailBoxHandle;

/**
 * @brief PS4 Controller Button Bitmasks
 * Used with the 'buttons' field in the PS4_DataPacket.
 * These map to the standard Bluepad32 / DualShock 4 bitmask layout.
 */

typedef enum {
    PS4_BTN_CROSS    = 0x0001, // 'X' button
    PS4_BTN_CIRCLE   = 0x0002, // 'O' button
    PS4_BTN_SQUARE   = 0x0004, // Square button
    PS4_BTN_TRIANGLE = 0x0008, // Triangle button
    PS4_BTN_SHARE    = 0x0010, // Share button
    PS4_BTN_OPTIONS  = 0x0020, // Options button
    PS4_BTN_L1       = 0x0040, // Left Bumper
    PS4_BTN_R1       = 0x0080, // Right Bumper
    PS4_BTN_L3       = 0x0100, // Left Stick Click
    PS4_BTN_R3       = 0x0200, // Right Stick Click
    PS4_BTN_PS       = 0x0400, // PlayStation Logo Button
    PS4_BTN_TOUCHPAD = 0x0800  // Center Touchpad Click
} PS4_Buttons_e;

/**
 * @brief PS4 D-Pad Direction Constants
 * Used with the 'dpad' field in the PS4_DataPacket.
 */
typedef enum {
    PS4_DPAD_CENTER     = 0x00,
    PS4_DPAD_UP         = 0x01,
    PS4_DPAD_UP_RIGHT   = 0x02,
    PS4_DPAD_RIGHT      = 0x03,
    PS4_DPAD_DOWN_RIGHT = 0x04,
    PS4_DPAD_DOWN       = 0x05,
    PS4_DPAD_DOWN_LEFT  = 0x06,
    PS4_DPAD_LEFT       = 0x07,
    PS4_DPAD_UP_LEFT    = 0x08
} PS4_Dpad_e;

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
