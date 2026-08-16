#ifndef __ROBSTRIDE05_H__
#define __ROBSTRIDE05_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

/* ================== Hardware Limits (RS05 Specs) ================== */
#define RS05_P_MIN           -12.57f
#define RS05_P_MAX            12.57f
#define RS05_V_MIN           -50.0f
#define RS05_V_MAX            50.0f
#define RS05_T_MIN           -5.5f
#define RS05_T_MAX            5.5f
#define RS05_KP_MIN           0.0f
#define RS05_KP_MAX           500.0f
#define RS05_KD_MIN           0.0f
#define RS05_KD_MAX           5.0f

/* ================== Communication Types ================== */
#define RS05_COMM_GET_ID            0x00
#define RS05_COMM_MOTION_CTRL       0x01
#define RS05_COMM_FEEDBACK          0x02
#define RS05_COMM_ENABLE            0x03
#define RS05_COMM_DISABLE           0x04
#define RS05_COMM_SET_ZERO          0x06
#define RS05_COMM_SET_CAN_ID        0x07
#define RS05_COMM_READ_PARAM        0x11
#define RS05_COMM_WRITE_PARAM       0x12
#define RS05_COMM_FAULT_FEEDBACK    0x15

/* ================== Parameter Register Addresses ================== */
/* Run mode: 0=Motion, 1=PP Position, 2=Speed, 3=Current, 5=CSP Position */
#define RS05_REG_RUN_MODE           0x7005
#define RS05_REG_IQ_REF             0x7006    // Current mode Iq target (-16~16 A)
#define RS05_REG_SPD_REF            0x700A    // Speed mode target (-33~33 rad/s)
#define RS05_REG_LIMIT_TORQUE       0x700B    // Torque limit
#define RS05_REG_CUR_KP             0x7010    // Current loop Kp
#define RS05_REG_CUR_KI             0x7011    // Current loop Ki
#define RS05_REG_LOC_REF            0x7016    // Position target (rad) – PP and CSP
#define RS05_REG_LIMIT_SPD          0x7017    // CSP position mode speed limit (0~33 rad/s)
#define RS05_REG_LIMIT_CUR          0x7018    // Current limit for speed/position modes

/* FIX Bug 4: PP position mode requires vel_max and acc_set, not limit_spd */
#define RS05_REG_ACC_RAD            0x7022    // Speed mode acceleration (rad/s²)
#define RS05_REG_VEL_MAX            0x7024    // PP position mode max speed (rad/s)
#define RS05_REG_ACC_SET            0x7025    // PP position mode acceleration (rad/s²)

/* ================== Control Modes ================== */
#define RS05_MODE_MOTION            0   // Motion (MIT-style) mode
#define RS05_MODE_POSITION_PP       1   // PP interpolated position mode
#define RS05_MODE_SPEED             2   // Speed mode
#define RS05_MODE_CURRENT           3   // Current (torque) mode
/* FIX Bug 3: CSP position mode is run_mode = 5, not 1 */
#define RS05_MODE_POSITION_CSP      5   // CSP cyclic synchronous position mode

/* Legacy alias – kept for source compatibility, but note it is PP, not CSP */
#define RS05_MODE_POSITION          RS05_MODE_POSITION_PP

/* ================== Decoding Macros (Type 2 Feedback ExtID) ================== */
/* Feedback ExtID layout (29 bits):
 *   Bit28:24  = comm type (0x02)
 *   Bit23:22  = mode status (0=Reset, 1=Cali, 2=Running)
 *   Bit21:16  = fault code (6 bits)
 *   Bit15:8   = motor CAN_ID
 *   Bit7:0    = master (host) CAN_ID
 */
#define RS05_RX_MASTER_ID(id)       (uint8_t)((id) & 0xFF)
#define RS05_RX_MOTOR_ID(id)        (uint8_t)(((id) >> 8) & 0xFF)
#define RS05_RX_ERR_CODE(id)        (uint8_t)(((id) >> 16) & 0x3F)
#define RS05_RX_HAS_ERR(id)         (uint8_t)((((id) >> 16) & 0x3F) > 0 ? 1 : 0)
#define RS05_RX_MODE_STA(id)        (uint8_t)(((id) >> 22) & 0x03)

/* Data payload parsing (Type 2 feedback, 2-byte big-endian chunks) */
#define RS05_DATA_ANGLE(data)       (uint16_t)(((data)[0] << 8) | (data)[1])
#define RS05_DATA_SPEED(data)       (uint16_t)(((data)[2] << 8) | (data)[3])
#define RS05_DATA_TORQUE(data)      (uint16_t)(((data)[4] << 8) | (data)[5])
#define RS05_DATA_TEMP(data)        (uint16_t)(((data)[6] << 8) | (data)[7])

/* ================== Data Structures ================== */
typedef struct {
    uint8_t master_id;    // Host CAN_ID echoed back by the motor
    uint8_t motor_id;     // Motor CAN_ID reported in feedback (FIX Bug 1)
    uint8_t err_code;     // 6-bit fault field from ExtID
    uint8_t has_error;    // 1 if any fault bit is set
    uint8_t mode_status;  // 0=Reset, 1=Calibration, 2=Running

    float angle;          // rad
    float speed;          // rad/s
    float torque;         // N·m
    float temp;           // °C
} RS05_Feedback_t;

typedef struct {
    uint8_t motor_id;
    uint8_t master_id;
    RS05_Feedback_t rx_data;
    uint64_t unique_id;   // 64-bit MCU identifier
} RS05_Motor_t;

/* ================== Function Prototypes ================== */
void RS05_Init(RS05_Motor_t* motor, uint8_t motor_id, uint8_t master_id);
void RS05_Enable(RS05_Motor_t* motor);
void RS05_Disable(RS05_Motor_t* motor);
/* FIX Bug 6: dedicated call to clear a latched fault (sets Byte[0]=1) */
void RS05_Disable_And_Clear_Fault(RS05_Motor_t* motor);
void RS05_Set_Zero(RS05_Motor_t* motor);

void RS05_Motion_Control(RS05_Motor_t* motor, float torque, float angle,
                         float speed, float kp, float kd);
void RS05_Set_Single_Parameter(RS05_Motor_t* motor, uint16_t index, float value);
void RS05_Get_Single_Parameter(RS05_Motor_t* motor, uint16_t index);
void RS05_Change_Mode(RS05_Motor_t* motor, uint8_t mode);

void RS05_Current_Control(RS05_Motor_t* motor, float current);

/* FIX Bug 5: speed control now accepts acceleration to match manual sequence */
void RS05_Speed_Control(RS05_Motor_t* motor, float speed, float accel_rad_s2);

/* FIX Bug 4: separate functions for CSP and PP position modes */
void RS05_Position_Control_CSP(RS05_Motor_t* motor, float position, float max_speed);
void RS05_Position_Control_PP(RS05_Motor_t* motor, float position,
                              float max_speed, float accel_rad_s2);

void RS05_Decode_Feedback(RS05_Motor_t* motor, uint32_t ext_id, uint8_t* data);

#ifdef __cplusplus
}
#endif

#endif // __ROBSTRIDE05_H__