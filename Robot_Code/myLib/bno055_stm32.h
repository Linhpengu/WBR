#ifndef BNO055_STM32_H_
#define BNO055_STM32_H_

#ifdef __cplusplus
  extern "C" {
#endif

// Fixed: Changed "i2c.h" to "main.h" to link with STM32CubeMX HAL variables correctly
#include "main.h"

#ifdef FREERTOS_ENABLED
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#endif

#include "bno055.h"

I2C_HandleTypeDef *_bno055_i2c_port;

void bno055_assignI2C(I2C_HandleTypeDef *hi2c_device) {
  _bno055_i2c_port = hi2c_device;
}

void bno055_delay(int time) {
#ifdef FREERTOS_ENABLED
  osDelay(time);
#else
  HAL_Delay(time);
#endif
}

void bno055_writeData(uint8_t reg, uint8_t data) {
  uint8_t txdata[2] = {reg, data};
  uint8_t status;
  status = HAL_I2C_Master_Transmit(_bno055_i2c_port, BNO055_I2C_ADDR << 1,
                                   txdata, sizeof(txdata), 10);
  if (status == HAL_OK) {
    return;
  }
  
  // NOTE: Printfs are commented out below to prevent STM32 FreeRTOS hard faults 
  // in the event of an I2C glitch.
  /*
  if (status == HAL_ERROR) {
    // printf("HAL_I2C_Master_Transmit HAL_ERROR\r\n");
  } else if (status == HAL_TIMEOUT) {
    // printf("HAL_I2C_Master_Transmit HAL_TIMEOUT\r\n");
  } else if (status == HAL_BUSY) {
    // printf("HAL_I2C_Master_Transmit HAL_BUSY\r\n");
  } else {
    // printf("Unknown status data %d", status);
  }

  uint32_t error = HAL_I2C_GetError(_bno055_i2c_port);
  if (error == HAL_I2C_ERROR_NONE) {
    return;
  } else if (error == HAL_I2C_ERROR_BERR) {
    // printf("HAL_I2C_ERROR_BERR\r\n");
  } else if (error == HAL_I2C_ERROR_ARLO) {
    // printf("HAL_I2C_ERROR_ARLO\r\n");
  } // ... and so on
  */
}

void bno055_readData(uint8_t reg, uint8_t *data, uint8_t len) {
  HAL_I2C_Master_Transmit(_bno055_i2c_port, BNO055_I2C_ADDR << 1, &reg, 1, 100);
  HAL_I2C_Master_Receive(_bno055_i2c_port, BNO055_I2C_ADDR << 1, data, len, 100);
}

bool bno055_checkConnection(void) {
    uint8_t reg = BNO055_CHIP_ID;
    uint8_t id = 0;
    
    // Attempt to transmit the register address we want to read
    if (HAL_I2C_Master_Transmit(_bno055_i2c_port, BNO055_I2C_ADDR << 1, &reg, 1, 10) != HAL_OK) {
        return false;
    }
    
    // Attempt to receive the 1-byte response
    if (HAL_I2C_Master_Receive(_bno055_i2c_port, BNO055_I2C_ADDR << 1, &id, 1, 10) != HAL_OK) {
        return false;
    }
    
    // If the ID matches, the bus and sensor are perfectly healthy
    return (id == BNO055_ID);
}

#ifdef __cplusplus
  }
#endif

#endif  // BNO055_STM32_H_