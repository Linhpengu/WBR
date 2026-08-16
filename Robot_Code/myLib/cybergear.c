#include "cybergear.h"
#include <string.h>
#include "cybergear_defs.h"

// --- PRIVATE MATH HELPERS ---
static uint16_t float_to_uint(float x, float x_min, float x_max, int bits) {
    if (bits > 16) bits = 16;
    float span = x_max - x_min;
    float offset = x_min;
    if(x > x_max) x = x_max;
    else if(x < x_min) x = x_min;
    return (uint16_t) ((x - offset) * ((float)((1 << bits) - 1)) / span);
}

static float uint_to_float(uint16_t x, float x_min, float x_max) {
    uint16_t type_max = 0xFFFF;
    float span = x_max - x_min;
    return (float)x / type_max * span + x_min;
}

// --- PRIVATE CAN TRANSMISSION HELPERS ---
static void _send_can_package(CyberGear_Handle *cg, uint8_t cmd_id, uint16_t option, uint8_t len, uint8_t* data) {
    CAN_TxHeaderTypeDef txHeader;
    uint32_t txMailbox;
    uint8_t txData[8] = {0};

    // --- FIX: WAIT FOR HARDWARE TRANSMIT MAILBOX TO BE FREE ---
    // At 1Mbps, a frame clears in ~130us. Polling this loop prevents 
    // configuration frames from being dropped during startup.
    uint32_t timeout = 0xFFFF; //0xFFFF
    while (HAL_CAN_GetTxMailboxesFreeLevel(cg->hcan) == 0) {
        timeout--;
        if (timeout == 0) {
            return; // Safety escape to prevent lockup if CAN lines are broken
        }
    }

    uint32_t ext_id = ((uint32_t)cmd_id << 24) | ((uint32_t)option << 8) | cg->motor_id;

    txHeader.ExtId = ext_id;
    txHeader.IDE = CAN_ID_EXT;
    txHeader.RTR = CAN_RTR_DATA;
    txHeader.DLC = len;
    txHeader.TransmitGlobalTime = DISABLE;

    if (data != NULL) {
        for (int i = 0; i < len; i++) {
            txData[i] = data[i];
        }
    }
    HAL_CAN_AddTxMessage(cg->hcan, &txHeader, txData, &txMailbox);
}

static void _send_can_float_package(CyberGear_Handle *cg, uint16_t addr, float value, float min, float max) {
    uint8_t data[8] = {0x00};
    
    data[0] = addr & 0x00FF;
    data[1] = addr >> 8;

    float val = (max < value) ? max : value;
    val = (min > value) ? min : value;
    
    memcpy(&data[4], &val, 4);
    _send_can_package(cg, CMD_RAM_WRITE, cg->master_id, 8, data);
}


// --- PUBLIC CORE FUNCTIONS ---
void CyberGear_Init(CyberGear_Handle *cg, CAN_HandleTypeDef *hcan, uint8_t master_id, uint8_t motor_id) {
    cg->hcan = hcan;
    cg->master_id = master_id;
    cg->motor_id = motor_id;
    cg->run_mode = MODE_MOTION; // Default
    memset(&cg->status, 0, sizeof(CyberGear_Status_t));
}

void CyberGear_InitMotor(CyberGear_Handle *cg, uint8_t mode) {
    CyberGear_Stop(cg);
    CyberGear_SetRunMode(cg, mode);
}

void CyberGear_Enable(CyberGear_Handle *cg) {
    uint8_t data[8] = {0x00};
    _send_can_package(cg, CMD_ENABLE, cg->master_id, 8, data);
}

void CyberGear_Stop(CyberGear_Handle *cg) {
    uint8_t data[8] = {0x00};
    _send_can_package(cg, CMD_STOP, cg->master_id, 8, data);
}

void CyberGear_SetRunMode(CyberGear_Handle *cg, uint8_t mode) {
    cg->run_mode = mode;
    uint8_t data[8] = {0x00};
    data[0] = ADDR_RUN_MODE & 0x00FF;
    data[1] = ADDR_RUN_MODE >> 8;
    data[4] = mode;
    _send_can_package(cg, CMD_RAM_WRITE, cg->master_id, 8, data);
}

void CyberGear_SetMotorCanId(CyberGear_Handle *cg, uint8_t new_can_id) {
    uint8_t data[8] = {0x00};
    uint16_t option = (new_can_id << 8) | cg->master_id;
    _send_can_package(cg, CMD_SET_CAN_ID, option, 8, data);
    cg->motor_id = new_can_id; 
}


// --- GLOBAL LIMIT SETTERS ---
void CyberGear_SetLimitSpeed(CyberGear_Handle *cg, float speed) {
    _send_can_float_package(cg, ADDR_LIMIT_SPEED, speed, 0.0f, V_MAX);
}

void CyberGear_SetLimitCurrent(CyberGear_Handle *cg, float current) {
    _send_can_float_package(cg, ADDR_LIMIT_CURRENT, current, 0.0f, I_MAX);
}

void CyberGear_SetLimitTorque(CyberGear_Handle *cg, float torque) {
    _send_can_float_package(cg, ADDR_LIMIT_TORQUE, torque, 0.0f, T_MAX);
}


// --- MOTION MODE ---
void CyberGear_SendMotionControl(CyberGear_Handle *cg, float pos, float speed, float torque, float kp, float kd) {
    uint8_t data[8] = {0x00};
    
    uint16_t p_int = float_to_uint(pos, POS_MIN, POS_MAX, 16);
    data[0] = p_int >> 8; data[1] = p_int & 0x00FF;

    uint16_t v_int = float_to_uint(speed, V_MIN, V_MAX, 16);
    data[2] = v_int >> 8; data[3] = v_int & 0x00FF;

    uint16_t kp_int = float_to_uint(kp, KP_MIN, KP_MAX, 16);
    data[4] = kp_int >> 8; data[5] = kp_int & 0x00FF;

    uint16_t kd_int = float_to_uint(kd, KD_MIN, KD_MAX, 16);
    data[6] = kd_int >> 8; data[7] = kd_int & 0x00FF;

    uint16_t t_int = float_to_uint(torque, T_MIN, T_MAX, 16);

    _send_can_package(cg, CMD_POSITION, t_int, 8, data);
}


// --- CURRENT MODE SETTERS ---
void CyberGear_SetCurrentKp(CyberGear_Handle *cg, float kp) {
    _send_can_float_package(cg, ADDR_CURRENT_KP, kp, KP_MIN, KP_MAX);
}
void CyberGear_SetCurrentKi(CyberGear_Handle *cg, float ki) {
    _send_can_float_package(cg, ADDR_CURRENT_KI, ki, KI_MIN, KI_MAX);
}
void CyberGear_SetCurrentFilterGain(CyberGear_Handle *cg, float gain) {
    _send_can_float_package(cg, ADDR_CURRENT_FILTER_GAIN, gain, CURRENT_FILTER_GAIN_MIN, CURRENT_FILTER_GAIN_MAX);
}
void CyberGear_SetCurrentRef(CyberGear_Handle *cg, float current) {
    _send_can_float_package(cg, ADDR_I_REF, current, I_MIN, I_MAX);
}


// --- POSITION MODE SETTERS ---
void CyberGear_SetPositionKp(CyberGear_Handle *cg, float kp) {
    _send_can_float_package(cg, ADDR_POSITION_KP, kp, KP_MIN, KP_MAX);
}
void CyberGear_SetPositionRef(CyberGear_Handle *cg, float position) {
    _send_can_float_package(cg, ADDR_POSITION_REF, position, POS_MIN, POS_MAX);
}


// --- SPEED MODE SETTERS ---
void CyberGear_SetSpeedKp(CyberGear_Handle *cg, float kp) {
    _send_can_float_package(cg, ADDR_SPEED_KP, kp, KP_MIN, KP_MAX);
}
void CyberGear_SetSpeedKi(CyberGear_Handle *cg, float ki) {
    _send_can_float_package(cg, ADDR_SPEED_KI, ki, KI_MIN, KI_MAX);
}
void CyberGear_SetSpeedRef(CyberGear_Handle *cg, float speed) {
    _send_can_float_package(cg, ADDR_SPEED_REF, speed, V_MIN, V_MAX);
}


// --- STATUS & TRACKING ---
void CyberGear_RequestStatus(CyberGear_Handle *cg) {
    uint8_t data[8] = {0x00};
    _send_can_package(cg, CMD_GET_STATUS, cg->master_id, 8, data);
}

void CyberGear_ProcessMessage(CyberGear_Handle *cg, CAN_RxHeaderTypeDef *rxHeader, uint8_t *data) {
    // CyberGear responds with bits 8-15 as the sender ID
    uint8_t sender_id = (rxHeader->ExtId & 0xFF00) >> 8;
    
    // Only process if this message came from this specific motor
    if (sender_id == cg->motor_id) {
        uint16_t raw_position = data[1] | (data[0] << 8);
        uint16_t raw_speed    = data[3] | (data[2] << 8);
        uint16_t raw_torque   = data[5] | (data[4] << 8);
        uint16_t raw_temp     = data[7] | (data[6] << 8);

        cg->status.position    = uint_to_float(raw_position, POS_MIN, POS_MAX);
        cg->status.speed       = uint_to_float(raw_speed, V_MIN, V_MAX);
        cg->status.torque      = uint_to_float(raw_torque, T_MIN, T_MAX);
        cg->status.temperature = raw_temp;
    }
}
