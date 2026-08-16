#ifndef __FATFS_SD_H
#define __FATFS_SD_H

#include "stm32f7xx_hal.h"
#include "diskio.h"

// Define your SPI and CS pins
extern SPI_HandleTypeDef hspi1;
#define HSPI_SDCARD     &hspi1
#define SD_CS_PORT      GPIOC
#define SD_CS_PIN       GPIO_PIN_7
#define SPI_TIMEOUT     100

// FatFs Linkers
DSTATUS SD_disk_initialize (BYTE pdrv);
DSTATUS SD_disk_status (BYTE pdrv);
DRESULT SD_disk_read (BYTE pdrv, BYTE* buff, DWORD sector, UINT count);
DRESULT SD_disk_write (BYTE pdrv, const BYTE* buff, DWORD sector, UINT count);
DRESULT SD_disk_ioctl (BYTE pdrv, BYTE cmd, void* buff);

#endif