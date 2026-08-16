#include "sd_logger.h"
#include <string.h>
#include <stdio.h>

// Global FatFs objects (Keeps them off the small RTOS task stack)
FATFS SD_FatFs;
FIL SD_File;

// Eziya's native FatFs driver targets Logical Drive 0 explicitly.
// We no longer need CubeMX's USERPath variable.
const char* SD_Drive = "0:/"; 

bool SD_Mount(void) {
    // Mount the SD card immediately to Drive 0. 
    FRESULT fres = f_mount(&SD_FatFs, SD_Drive, 1); 
    return (fres == FR_OK);
}

void SD_Unmount(void) {
    // Unmount to safely flush data to the physical SD card memory
    f_mount(NULL, SD_Drive, 0);
}

bool SD_LogData(const char* filename, const char* data_string) {
    FRESULT fres;
    UINT bytesWritten;
    char full_path[32];
    // Combine the logical drive path with the filename (e.g., "0:/robotlog.csv")
    sprintf(full_path, "%s%s", SD_Drive, filename);
    // Open the file. Create it if it doesn't exist.
    fres = f_open(&SD_File, full_path, FA_WRITE | FA_OPEN_ALWAYS);
    if (fres == FR_OK) {
        // Move the pointer to the end of the file so we APPEND data, not overwrite it
        fres = f_lseek(&SD_File, f_size(&SD_File)); 
        if (fres == FR_OK) {
            // Write the new string of data
            f_write(&SD_File, data_string, strlen(data_string), &bytesWritten);
        }
        // Close the file to finalize the write operation
        f_close(&SD_File);
        return true;
    }
    return false;
}

bool SD_ReadData(const char* filename, char* buffer, uint16_t buffer_size) {
    FRESULT fres;
    UINT bytesRead;
    char full_path[32];
    
    sprintf(full_path, "%s%s", SD_Drive, filename);

    fres = f_open(&SD_File, full_path, FA_READ);
    if (fres == FR_OK) {
        // Read the data and ensure we don't overflow the buffer
        f_read(&SD_File, buffer, buffer_size - 1, &bytesRead);
        buffer[bytesRead] = '\0'; // Safely terminate the string
        f_close(&SD_File);
        return true;
    }
    return false;
}