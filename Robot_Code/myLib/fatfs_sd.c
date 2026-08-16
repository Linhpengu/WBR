/*
 * Adapted from eziya/stm32_spi_sdcard for STM32F7 + FreeRTOS
 */
#include "fatfs_sd.h"
#include "cmsis_os.h" // Add this at the top for osThreadYield()
#include <string.h>    // <--- ADD THIS LINE HERE
#define true  1
#define false 0
#define bool BYTE

static volatile DSTATUS Stat = STA_NOINIT;
static uint8_t CardType;
static uint8_t PowerFlag = 0;

// SD Card Commands
#define CMD0    (0)         /* GO_IDLE_STATE */
#define CMD1    (1)         /* SEND_OP_COND (MMC) */
#define ACMD41  (0x80+41)   /* SEND_OP_COND (SDC) */
#define CMD8    (8)         /* SEND_IF_COND */
#define CMD9    (9)         /* SEND_CSD */
#define CMD10   (10)        /* SEND_CID */
#define CMD12   (12)        /* STOP_TRANSMISSION */
#define CMD16   (16)        /* SET_BLOCKLEN */
#define CMD17   (17)        /* READ_SINGLE_BLOCK */
#define CMD18   (18)        /* READ_MULTIPLE_BLOCK */
#define CMD23   (23)        /* SET_BLOCK_COUNT (MMC) */
#define ACMD23  (0x80+23)   /* SET_WR_BLK_ERASE_COUNT (SDC) */
#define CMD24   (24)        /* WRITE_BLOCK */
#define CMD25   (25)        /* WRITE_MULTIPLE_BLOCK */
#define CMD32   (32)        /* ERASE_ER_BLK_START */
#define CMD33   (33)        /* ERASE_ER_BLK_END */
#define CMD38   (38)        /* ERASE */
#define CMD55   (55)        /* APP_CMD */
#define CMD58   (58)        /* READ_OCR */

// Chip Select Macros
#define SELECT()    HAL_GPIO_WritePin(SD_CS_PORT, SD_CS_PIN, GPIO_PIN_RESET)
#define DESELECT()  HAL_GPIO_WritePin(SD_CS_PORT, SD_CS_PIN, GPIO_PIN_SET)

// --- SPI WRAPPERS (STM32F7 OVERRUN PROTECTED) ---
static void SPI_TxByte(uint8_t data) {
    uint8_t rx_dummy;
    HAL_SPI_TransmitReceive(HSPI_SDCARD, &data, &rx_dummy, 1, SPI_TIMEOUT);
}

static uint8_t SPI_RxByte(void) {
    uint8_t dummy = 0xFF;
    uint8_t data = 0xFF;
    HAL_SPI_TransmitReceive(HSPI_SDCARD, &dummy, &data, 1, SPI_TIMEOUT);
    return data;
}

static void SPI_RxBytePtr(uint8_t *buff) {
    *buff = SPI_RxByte();
}

// --- EZIYA TIMEOUT LOGIC (FREERTOS SAFE) ---
static uint8_t SD_ReadyWait(void) {
    uint8_t res;
    uint32_t tickstart = HAL_GetTick();
    SPI_RxByte(); // Dummy read
    do {
        res = SPI_RxByte();
				if (res != 0xFF) {
            osThreadYield(); // <--- ADD THIS: Let the robot balance while we wait!
        }
    } while ((res != 0xFF) && ((HAL_GetTick() - tickstart) < 500));
    return res;
}

static void SD_PowerOn(void) {
    uint8_t args[6];
    uint32_t cnt = 0x1FFF;

    DESELECT();
    for(int i = 0; i < 10; i++) {
        SPI_TxByte(0xFF);
    }
    SELECT();
    
    args[0] = CMD0 | 0x40;
    args[1] = 0; args[2] = 0; args[3] = 0; args[4] = 0;
    args[5] = 0x95;
    
    for(int i = 0; i < 6; i++) {
        SPI_TxByte(args[i]);
    }
    
    while((SPI_RxByte() != 0x01) && cnt) {
        cnt--;
    }
    DESELECT();
    SPI_TxByte(0xFF);
    PowerFlag = 1;
}

static void SD_PowerOff(void) {
    PowerFlag = 0;
}

static uint8_t SD_CheckPower(void) {
    return PowerFlag;
}

static uint8_t SD_SendCmd(uint8_t cmd, uint32_t arg) {
    uint8_t res, n;
    
    if (cmd & 0x80) {
        cmd &= 0x7F;
        res = SD_SendCmd(CMD55, 0);
        if (res > 1) return res;
    }
    
    if (cmd != CMD12) {
        DESELECT();
        SPI_TxByte(0xFF);
        SELECT();
        if (SD_ReadyWait() != 0xFF) return 0xFF;
    }
    
    SPI_TxByte(cmd | 0x40);
    SPI_TxByte((uint8_t)(arg >> 24));
    SPI_TxByte((uint8_t)(arg >> 16));
    SPI_TxByte((uint8_t)(arg >> 8));
    SPI_TxByte((uint8_t)arg);
    
    n = 0x01;
    if (cmd == CMD0) n = 0x95;
    if (cmd == CMD8) n = 0x87;
    SPI_TxByte(n);
    
    if (cmd == CMD12) SPI_RxByte();
    
    n = 10;
    do {
        res = SPI_RxByte();
    } while ((res & 0x80) && --n);
    
    return res;
}

//static uint8_t SD_RxDataBlock(BYTE *buff, UINT btr) {
//    uint8_t token;
//    uint32_t tickstart = HAL_GetTick();
//    
//    do {
//        token = SPI_RxByte();
//    } while((token == 0xFF) && ((HAL_GetTick() - tickstart) < 200));
//    
//    if(token != 0xFE) return 0;
//    
//    do {
//        SPI_RxBytePtr(buff++);
//        SPI_RxBytePtr(buff++);
//    } while(btr -= 2);
//    
//    SPI_RxByte(); // Discard CRC
//    SPI_RxByte();
//    return 1;
//}

//#if _USE_WRITE == 1
//static uint8_t SD_TxDataBlock(const uint8_t *buff, BYTE token) {
//    uint8_t resp;
//    if (SD_ReadyWait() != 0xFF) return 0;
//    
//    SPI_TxByte(token);
//    if (token != 0xFD) {
//        uint16_t btr = 512;
//        do {
//            SPI_TxByte(*buff++);
//            SPI_TxByte(*buff++);
//        } while(btr -= 2);
//        
//        SPI_TxByte(0xFF); // CRC
//        SPI_TxByte(0xFF);
//        
//        resp = SPI_RxByte();
//        if ((resp & 0x1F) != 0x05) return 0;
//    }
//    return 1;
//}
//#endif

// --- 512-byte Dummy Buffer for DMA Reads ---
// SD Cards require the MOSI line to be kept HIGH (0xFF) while reading data.
static uint8_t dummy_tx_buffer[512]; 
static uint8_t dummy_initialized = 0;


static uint8_t SD_RxDataBlock(BYTE *buff, UINT btr) {
    uint8_t token;
    uint32_t tickstart = HAL_GetTick();
    
    // 1. Wait for the data token (0xFE)
    do {
        token = SPI_RxByte();
    } while((token == 0xFF) && ((HAL_GetTick() - tickstart) < 200));
    
    if(token != 0xFE) return 0;
    
    // 2. Initialize the dummy 0xFF buffer once
    if (!dummy_initialized) {
        memset(dummy_tx_buffer, 0xFF, sizeof(dummy_tx_buffer));
        dummy_initialized = 1;
    }

    // 3. CACHE MAINTENANCE (CRITICAL FOR STM32F7)
    // Because the F7 has a hardware cache, we must force the CPU to look at 
    // the physical RAM that the DMA is writing to, not stale cached memory.
    SCB_InvalidateDCache_by_Addr((uint32_t*)buff, btr);

    // 4. Trigger the hardware DMA transfer
    HAL_SPI_TransmitReceive_DMA(HSPI_SDCARD, dummy_tx_buffer, buff, btr);
    
    // 5. Wait for the DMA hardware to finish
    while (HAL_SPI_GetState(HSPI_SDCARD) != HAL_SPI_STATE_READY) {
        // YIELD THE CPU: Let the robot balancing task run while the DMA works!
        osThreadYield(); 
    }
    
    // 6. Read and discard the 2-byte CRC
    SPI_RxByte(); 
    SPI_RxByte();
    
    return 1;
}

#if _USE_WRITE == 1
static uint8_t SD_TxDataBlock(const uint8_t *buff, BYTE token) {
    uint8_t resp;
    
    // 1. Wait until SD card is ready to receive
    if (SD_ReadyWait() != 0xFF) return 0;
    
    // 2. Send the Start Block token (usually 0xFC or 0xFE)
    SPI_TxByte(token);
    
    if (token != 0xFD) {
        
        // 3. CACHE MAINTENANCE (CRITICAL FOR STM32F7)
        // Flush the CPU cache to physical RAM so the DMA hardware can see the latest data.
        SCB_CleanDCache_by_Addr((uint32_t*)buff, 512);

        // 4. Trigger the hardware DMA transfer
        HAL_SPI_Transmit_DMA(HSPI_SDCARD, (uint8_t*)buff, 512);
        
        // 5. Wait for the DMA hardware to finish
        while (HAL_SPI_GetState(HSPI_SDCARD) != HAL_SPI_STATE_READY) {
            // YIELD THE CPU: Let the robot balancing task run while the DMA works!
            osThreadYield();
        }
        
        // 6. Send dummy 2-byte CRC
        SPI_TxByte(0xFF); 
        SPI_TxByte(0xFF);
        
        // 7. Check the SD card data response token
        resp = SPI_RxByte();
        if ((resp & 0x1F) != 0x05) return 0; // 0x05 means Data Accepted
    }
    return 1;
}
#endif

// --- FATFS REQUIRED FUNCTIONS ---

DSTATUS SD_disk_initialize(BYTE pdrv) {
    uint8_t n, cmd, ty, ocr[4];
    if (pdrv) return STA_NOINIT;
    
    __HAL_SPI_CLEAR_OVRFLAG(HSPI_SDCARD); // Clear hardware lockups
    
    if (Stat & STA_NODISK) return Stat;
    SD_PowerOn();
    
    SELECT();
    ty = 0;
    if (SD_SendCmd(CMD0, 0) == 1) {
        uint32_t tickstart = HAL_GetTick();
        if (SD_SendCmd(CMD8, 0x1AA) == 1) {
            for (n = 0; n < 4; n++) ocr[n] = SPI_RxByte();
            if (ocr[2] == 0x01 && ocr[3] == 0xAA) {
                while (((HAL_GetTick() - tickstart) < 1000) && SD_SendCmd(ACMD41, 1UL << 30));
                if (((HAL_GetTick() - tickstart) < 1000) && SD_SendCmd(CMD58, 0) == 0) {
                    for (n = 0; n < 4; n++) ocr[n] = SPI_RxByte();
                    ty = (ocr[0] & 0x40) ? 2 : 1;
                }
            }
        } else {
            cmd = (SD_SendCmd(ACMD41, 0) <= 1) ? ACMD41 : CMD1;
            while (((HAL_GetTick() - tickstart) < 1000) && SD_SendCmd(cmd, 0));
            if (((HAL_GetTick() - tickstart) < 1000) || SD_SendCmd(CMD16, 512) != 0) ty = 0;
        }
    }
    CardType = ty;
    DESELECT();
    SPI_RxByte();
    
    if (ty) Stat &= ~STA_NOINIT;
    else { SD_PowerOff(); Stat = STA_NOINIT; }
    
    return Stat;
}

DSTATUS SD_disk_status(BYTE pdrv) {
    return (pdrv == 0) ? Stat : STA_NOINIT;
}

DRESULT SD_disk_read(BYTE pdrv, BYTE* buff, DWORD sector, UINT count) {
    if (pdrv || !count) return RES_PARERR;
    if (Stat & STA_NOINIT) return RES_NOTRDY;
    if (!(CardType & 2)) sector *= 512;
    
    if (count == 1) {
        if ((SD_SendCmd(CMD17, sector) == 0) && SD_RxDataBlock(buff, 512)) count = 0;
    } else {
        if (SD_SendCmd(CMD18, sector) == 0) {
            do {
                if (!SD_RxDataBlock(buff, 512)) break;
                buff += 512;
            } while (--count);
            SD_SendCmd(CMD12, 0);
        }
    }
    DESELECT();
    SPI_RxByte();
    return count ? RES_ERROR : RES_OK;
}

#if _USE_WRITE == 1
DRESULT SD_disk_write(BYTE pdrv, const BYTE* buff, DWORD sector, UINT count) {
    if (pdrv || !count) return RES_PARERR;
    if (Stat & STA_NOINIT) return RES_NOTRDY;
    if (Stat & STA_PROTECT) return RES_WRPRT;
    if (!(CardType & 2)) sector *= 512;
    
    if (count == 1) {
        if ((SD_SendCmd(CMD24, sector) == 0) && SD_TxDataBlock(buff, 0xFE)) count = 0;
    } else {
        if (CardType & 2) { SD_SendCmd(CMD55, 0); SD_SendCmd(CMD23, count); }
        if (SD_SendCmd(CMD25, sector) == 0) {
            do {
                if (!SD_TxDataBlock(buff, 0xFC)) break;
                buff += 512;
            } while (--count);
            if (!SD_TxDataBlock(0, 0xFD)) count = 1;
        }
    }
    DESELECT();
    SPI_RxByte();
    return count ? RES_ERROR : RES_OK;
}
#endif

#if _USE_IOCTL == 1
DRESULT SD_disk_ioctl(BYTE pdrv, BYTE cmd, void* buff) {
    DRESULT res = RES_ERROR;
    if (pdrv) return RES_PARERR;
    if (Stat & STA_NOINIT) return RES_NOTRDY;
    
    switch (cmd) {
        case CTRL_SYNC:
            SELECT();
            if (SD_ReadyWait() == 0xFF) res = RES_OK;
            break;
        case GET_SECTOR_SIZE:
            *(WORD*)buff = 512; res = RES_OK;
            break;
        case GET_BLOCK_SIZE:
            *(DWORD*)buff = 8; res = RES_OK;
            break;
    }
    DESELECT();
    SPI_RxByte();
    return res;
}
#endif