#ifndef CYBERGEAR_H
#define CYBERGEAR_H

#include "stm32f7xx_hal.h" // Change to your specific STM32 family if needed


// --- Status Structure ---
typedef struct {
    float position;
    float speed;
    float torque;
    uint16_t temperature;
} CyberGear_Status_t;

// --- Main Object Handle ---
typedef struct {
    CAN_HandleTypeDef *hcan;
    uint8_t master_id;
    uint8_t motor_id;
    uint8_t run_mode;
    CyberGear_Status_t status;
} CyberGear_Handle;

// --- Initialization & Core Functions ---
void CyberGear_Init(CyberGear_Handle *cg, CAN_HandleTypeDef *hcan, uint8_t master_id, uint8_t motor_id);
void CyberGear_InitMotor(CyberGear_Handle *cg, uint8_t mode);
void CyberGear_Enable(CyberGear_Handle *cg);
void CyberGear_Stop(CyberGear_Handle *cg);
void CyberGear_SetRunMode(CyberGear_Handle *cg, uint8_t mode);
void CyberGear_SetMotorCanId(CyberGear_Handle *cg, uint8_t new_can_id);

// --- Global Limits ---
void CyberGear_SetLimitSpeed(CyberGear_Handle *cg, float speed);
void CyberGear_SetLimitCurrent(CyberGear_Handle *cg, float current);
void CyberGear_SetLimitTorque(CyberGear_Handle *cg, float torque);

// --- Motion Mode ---
void CyberGear_SendMotionControl(CyberGear_Handle *cg, float pos, float speed, float torque, float kp, float kd);

// --- Current Mode ---
void CyberGear_SetCurrentKp(CyberGear_Handle *cg, float kp);
void CyberGear_SetCurrentKi(CyberGear_Handle *cg, float ki);
void CyberGear_SetCurrentFilterGain(CyberGear_Handle *cg, float gain);
void CyberGear_SetCurrentRef(CyberGear_Handle *cg, float current);

// --- Position Mode ---
void CyberGear_SetPositionKp(CyberGear_Handle *cg, float kp);
void CyberGear_SetPositionRef(CyberGear_Handle *cg, float position);

// --- Speed Mode ---
void CyberGear_SetSpeedKp(CyberGear_Handle *cg, float kp);
void CyberGear_SetSpeedKi(CyberGear_Handle *cg, float ki);
void CyberGear_SetSpeedRef(CyberGear_Handle *cg, float speed);

// --- Tracking & Status ---
void CyberGear_RequestStatus(CyberGear_Handle *cg);
void CyberGear_ProcessMessage(CyberGear_Handle *cg, CAN_RxHeaderTypeDef *rxHeader, uint8_t *data);
#endif