#ifndef INA226_H
#define INA226_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f7xx_hal.h" // Change to your specific STM32 family if not F7

// STM32 requires I2C addresses to be shifted left by 1 bit
#define INA226_ADDRESS_DEFAULT  (0x40 << 1) 

// INA226 Registers
#define INA226_REG_CONFIG       0x00
#define INA226_REG_SHUNTV       0x01
#define INA226_REG_BUSV         0x02
#define INA226_REG_POWER        0x03
#define INA226_REG_CURRENT      0x04
#define INA226_REG_CALIBRATION  0x05

// Sensor Handle Struct
typedef struct {
    I2C_HandleTypeDef *hi2c;
    uint8_t address;
    float current_lsb;
} INA226_HandleTypeDef;

// Public Functions
void INA226_Init(INA226_HandleTypeDef *hina, I2C_HandleTypeDef *hi2c, uint8_t address);
void INA226_Config_001R(INA226_HandleTypeDef *hina); 

float INA226_GetBusVoltage(INA226_HandleTypeDef *hina);
float INA226_GetShuntVoltage(INA226_HandleTypeDef *hina);
float INA226_GetCurrent(INA226_HandleTypeDef *hina);
float INA226_GetPower(INA226_HandleTypeDef *hina);

#ifdef __cplusplus
}
#endif

#endif // INA226_H