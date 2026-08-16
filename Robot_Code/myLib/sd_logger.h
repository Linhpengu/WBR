#ifndef SD_LOGGER_H
#define SD_LOGGER_H

#include "fatfs.h"
#include <stdbool.h>

// Expose the global FatFs objects so we don't blow up the RTOS stack
extern FATFS SD_FatFs;
extern FIL SD_File;

bool SD_Mount(void);
void SD_Unmount(void);
bool SD_LogData(const char* filename, const char* data_string);
bool SD_ReadData(const char* filename, char* buffer, uint16_t buffer_size);

#endif