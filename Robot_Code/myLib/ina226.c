#include "ina226.h"

// --- PRIVATE HARDWARE I2C HELPERS ---

static void INA226_WriteReg(INA226_HandleTypeDef *hina, uint8_t reg, uint16_t value) {
    uint8_t data[3];
    data[0] = reg;
    data[1] = (value >> 8) & 0xFF; // High Byte
    data[2] = value & 0xFF;        // Low Byte
    HAL_I2C_Master_Transmit(hina->hi2c, hina->address, data, 3, 100);
}

static uint16_t INA226_ReadReg(INA226_HandleTypeDef *hina, uint8_t reg) {
    uint8_t data[2];
    // Send register pointer
    HAL_I2C_Master_Transmit(hina->hi2c, hina->address, &reg, 1, 100);
    // Read 2 bytes
    HAL_I2C_Master_Receive(hina->hi2c, hina->address, data, 2, 100);
    return (data[0] << 8) | data[1];
}

// --- PUBLIC FUNCTIONS ---

void INA226_Init(INA226_HandleTypeDef *hina, I2C_HandleTypeDef *hi2c, uint8_t address) {
    hina->hi2c = hi2c;
    hina->address = address;
    hina->current_lsb = 0.0f; // Set during configuration
}

void INA226_Config_001R(INA226_HandleTypeDef *hina) {
    // 1. Set the Current LSB to 1mA (0.001A)
    hina->current_lsb = 0.001f; 

    // 2. Write the 0.001R Calibration Value (5120)
    INA226_WriteReg(hina, INA226_REG_CALIBRATION, 5120);

    // 3. Set the Configuration Register
    // 0x4127 is the default: 4 Averages, 1.1ms conversion, Continuous Shunt & Bus Mode
    INA226_WriteReg(hina, INA226_REG_CONFIG, 0x4127);
}

float INA226_GetBusVoltage(INA226_HandleTypeDef *hina) {
    uint16_t val = INA226_ReadReg(hina, INA226_REG_BUSV);
    // LSB = 1.25 mV
    return (float)val * 0.00125f; 
}

float INA226_GetShuntVoltage(INA226_HandleTypeDef *hina) {
    int16_t val = (int16_t)INA226_ReadReg(hina, INA226_REG_SHUNTV);
    // LSB = 2.5 uV
    return (float)val * 0.0000025f; 
}

float INA226_GetCurrent(INA226_HandleTypeDef *hina) {
    int16_t val = (int16_t)INA226_ReadReg(hina, INA226_REG_CURRENT);
    // LSB dynamically set (0.001 A)
    return (float)val * hina->current_lsb;
}

float INA226_GetPower(INA226_HandleTypeDef *hina) {
    uint16_t val = INA226_ReadReg(hina, INA226_REG_POWER);
    // Power LSB is always 25 times the Current LSB
    return (float)val * (25.0f * hina->current_lsb); 
}