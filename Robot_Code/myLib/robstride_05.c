#include "robstride_05.h"
#include <string.h>

extern CAN_HandleTypeDef hcan3;
static uint32_t txMailbox;

/* ================== Private Conversion Helpers ================== */
static int float_to_uint(float x, float x_min, float x_max, int bits) {
    float span = x_max - x_min;
    float offset = x_min;
    if (x > x_max) x = x_max;
    else if (x < x_min) x = x_min;
    return (int)((x - offset) * ((float)((1 << bits) - 1)) / span);
}

static float uint_to_float(int x, float x_min, float x_max, int bits) {
    uint32_t span = (1 << bits) - 1;
    float offset = x_min;
    return ((float)x / span) * (x_max - x_min) + offset;
}

/* ================== Private CAN Transmitter ================== */
static void RS05_Send_Frame(uint8_t mode, uint16_t data_val,
                            uint8_t target_id, uint8_t* tx_data) {
    CAN_TxHeaderTypeDef TxHeader;
    uint8_t payload[8] = {0};

    TxHeader.IDE = CAN_ID_EXT;
    TxHeader.RTR = CAN_RTR_DATA;
    TxHeader.DLC = 8;

    /* 29-bit ExtID layout:
     *   Bit28:24  = comm type  (5 bits)
     *   Bit23:8   = data_val   (16 bits – torque in Type 1, master_id elsewhere)
     *   Bit7:0    = target_id  (motor CAN_ID)
     */
    TxHeader.ExtId = ((uint32_t)mode << 24)
                   | ((uint32_t)data_val << 8)
                   | target_id;

    if (tx_data != NULL) {
        memcpy(payload, tx_data, 8);
    }

    /*
     * FIX Bug 2: The previous code spun waiting for a free mailbox and then
     * aborted ALL three mailboxes on timeout. That cancelled in-flight
     * messages queued for the OTHER motor, corrupting the CAN frame and
     * dropping commands silently.
     *
     * Correct approach: if the bus is momentarily full, drop *this* frame
     * and return. The caller's control loop will try again next cycle.
     * Never abort a mailbox that belongs to a different motor's transmission.
     */
    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan3) == 0) {
        return; // Bus busy – drop this frame, do NOT abort in-flight TX
    }

    HAL_CAN_AddTxMessage(&hcan3, &TxHeader, payload, &txMailbox);
}

/* ================== Public Implementations ================== */

void RS05_Init(RS05_Motor_t* motor, uint8_t motor_id, uint8_t master_id) {
    motor->motor_id  = motor_id;
    motor->master_id = master_id;
    memset(&motor->rx_data, 0, sizeof(RS05_Feedback_t));
}

void RS05_Enable(RS05_Motor_t* motor) {
    /* Type 3: Bit23:8 = master_id, Bit7:0 = motor_id, data = all zeros */
    RS05_Send_Frame(RS05_COMM_ENABLE, motor->master_id, motor->motor_id, NULL);
}

void RS05_Disable(RS05_Motor_t* motor) {
    /* Type 4 normal stop: Byte[0] = 0 (payload is zeroed by default) */
    RS05_Send_Frame(RS05_COMM_DISABLE, motor->master_id, motor->motor_id, NULL);
}

/* FIX Bug 6: send stop + clear-fault (Byte[0] = 1) in a single frame */
void RS05_Disable_And_Clear_Fault(RS05_Motor_t* motor) {
    uint8_t payload[8] = {1, 0, 0, 0, 0, 0, 0, 0};
    RS05_Send_Frame(RS05_COMM_DISABLE, motor->master_id, motor->motor_id, payload);
}

void RS05_Set_Zero(RS05_Motor_t* motor) {
    /* Type 6: Byte[0] must be 1 */
    uint8_t payload[8] = {1, 0, 0, 0, 0, 0, 0, 0};
    RS05_Send_Frame(RS05_COMM_SET_ZERO, motor->master_id, motor->motor_id, payload);
}

void RS05_Motion_Control(RS05_Motor_t* motor, float torque, float angle,
                         float speed, float kp, float kd) {
    uint8_t payload[8];

    /* Type 1: torque sits in ExtID bits 23:8 as a 16-bit unsigned integer */
    uint16_t torque_int = (uint16_t)float_to_uint(torque, RS05_T_MIN, RS05_T_MAX, 16);

    payload[0] = float_to_uint(angle, RS05_P_MIN, RS05_P_MAX, 16) >> 8;
    payload[1] = float_to_uint(angle, RS05_P_MIN, RS05_P_MAX, 16);
    payload[2] = float_to_uint(speed, RS05_V_MIN, RS05_V_MAX, 16) >> 8;
    payload[3] = float_to_uint(speed, RS05_V_MIN, RS05_V_MAX, 16);
    payload[4] = float_to_uint(kp,    RS05_KP_MIN, RS05_KP_MAX, 16) >> 8;
    payload[5] = float_to_uint(kp,    RS05_KP_MIN, RS05_KP_MAX, 16);
    payload[6] = float_to_uint(kd,    RS05_KD_MIN, RS05_KD_MAX, 16) >> 8;
    payload[7] = float_to_uint(kd,    RS05_KD_MIN, RS05_KD_MAX, 16);

    RS05_Send_Frame(RS05_COMM_MOTION_CTRL, torque_int, motor->motor_id, payload);
}

void RS05_Set_Single_Parameter(RS05_Motor_t* motor, uint16_t index, float value) {
    uint8_t payload[8] = {0};

    /* Type 18 payload layout (little-endian):
     *   Byte 0-1: register index
     *   Byte 2-3: 0x0000
     *   Byte 4-7: float value
     */
    memcpy(&payload[0], &index, 2);
    memcpy(&payload[4], &value, 4);

    RS05_Send_Frame(RS05_COMM_WRITE_PARAM, motor->master_id, motor->motor_id, payload);
}

void RS05_Get_Single_Parameter(RS05_Motor_t* motor, uint16_t index) {
    uint8_t payload[8] = {0};
    memcpy(&payload[0], &index, 2);
    RS05_Send_Frame(RS05_COMM_READ_PARAM, motor->master_id, motor->motor_id, payload);
}

void RS05_Change_Mode(RS05_Motor_t* motor, uint8_t mode) {
    /* run_mode register is uint8_t (1 byte); write it at Byte[4] */
    uint8_t payload[8] = {0};
    uint16_t index = RS05_REG_RUN_MODE;

    memcpy(&payload[0], &index, 2);
    payload[4] = mode;

    RS05_Send_Frame(RS05_COMM_WRITE_PARAM, motor->master_id, motor->motor_id, payload);
}

/* ---- Individual mode helpers ---- */

void RS05_Current_Control(RS05_Motor_t* motor, float current) {
    RS05_Set_Single_Parameter(motor, RS05_REG_IQ_REF, current);
}

/*
 * FIX Bug 5: The manual's speed-mode sequence (section 4.3.3) requires
 * writing limit_cur, acc_rad, *and* spd_ref.  The original code only
 * wrote spd_ref, so the motor used its stored default acceleration, which
 * could be 0 or very low and cause the motor to appear unresponsive.
 *
 * Call RS05_Change_Mode(motor, RS05_MODE_SPEED) and RS05_Enable() first.
 */
void RS05_Speed_Control(RS05_Motor_t* motor, float speed, float accel_rad_s2) {
    RS05_Set_Single_Parameter(motor, RS05_REG_ACC_RAD, accel_rad_s2);
    HAL_Delay(1);
    RS05_Set_Single_Parameter(motor, RS05_REG_SPD_REF, speed);
}

/*
 * FIX Bug 4 (CSP variant): CSP position mode (run_mode = 5) uses
 * limit_spd (0x7017) to cap speed, then sets loc_ref (0x7016).
 *
 * Call RS05_Change_Mode(motor, RS05_MODE_POSITION_CSP) and RS05_Enable()
 * before calling this function.
 */
void RS05_Position_Control_CSP(RS05_Motor_t* motor, float position, float max_speed) {
    RS05_Set_Single_Parameter(motor, RS05_REG_LIMIT_SPD, max_speed); // 0x7017
    HAL_Delay(1);
    RS05_Set_Single_Parameter(motor, RS05_REG_LOC_REF, position);    // 0x7016
}

/*
 * FIX Bug 4 (PP variant): PP position mode (run_mode = 1) uses vel_max
 * (0x7024) and acc_set (0x7025) – completely different registers from CSP.
 * The original RS05_Position_Control silently used the CSP register set,
 * so PP mode would receive the wrong speed parameter and never accelerate.
 *
 * Call RS05_Change_Mode(motor, RS05_MODE_POSITION_PP) and RS05_Enable()
 * before calling this function.
 */
void RS05_Position_Control_PP(RS05_Motor_t* motor, float position,
                              float max_speed, float accel_rad_s2) {
    RS05_Set_Single_Parameter(motor, RS05_REG_VEL_MAX, max_speed);   // 0x7024
    HAL_Delay(1);
    RS05_Set_Single_Parameter(motor, RS05_REG_ACC_SET, accel_rad_s2); // 0x7025
    HAL_Delay(1);
    RS05_Set_Single_Parameter(motor, RS05_REG_LOC_REF, position);    // 0x7016
}

/* ================== Feedback Decoding (Call in CAN RX Callback) ================== */
void RS05_Decode_Feedback(RS05_Motor_t* motor, uint32_t ext_id, uint8_t* data) {
    uint8_t comm_type = (ext_id >> 24) & 0x1F;

    if (comm_type == RS05_COMM_FEEDBACK) {
        /* Filter: only accept feedback that originated from our motor */
        if (RS05_RX_MOTOR_ID(ext_id) == motor->motor_id) {

            motor->rx_data.master_id   = RS05_RX_MASTER_ID(ext_id);
            /* FIX Bug 1: motor_id was read from the ExtID but never stored */
            motor->rx_data.motor_id    = RS05_RX_MOTOR_ID(ext_id);
            motor->rx_data.err_code    = RS05_RX_ERR_CODE(ext_id);
            motor->rx_data.has_error   = RS05_RX_HAS_ERR(ext_id);
            motor->rx_data.mode_status = RS05_RX_MODE_STA(ext_id);

            motor->rx_data.angle  = uint_to_float(RS05_DATA_ANGLE(data),
                                        RS05_P_MIN, RS05_P_MAX, 16);
            motor->rx_data.speed  = uint_to_float(RS05_DATA_SPEED(data),
                                        RS05_V_MIN, RS05_V_MAX, 16);
            motor->rx_data.torque = uint_to_float(RS05_DATA_TORQUE(data),
                                        RS05_T_MIN, RS05_T_MAX, 16);
            motor->rx_data.temp   = RS05_DATA_TEMP(data) / 10.0f;
        }
    }
    else if (comm_type == RS05_COMM_GET_ID) {
        /* Broadcast ID ping: accept replies addressed to us or a discovery 0xFE */
        if ((ext_id & 0xFF) == 0xFE || RS05_RX_MOTOR_ID(ext_id) == motor->motor_id) {
            memcpy(&motor->unique_id, data, 8);
            motor->motor_id = RS05_RX_MOTOR_ID(ext_id); // update on discovery
        }
    }
}