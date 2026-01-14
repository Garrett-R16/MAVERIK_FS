#include "LOG.h"
/*
 * LOG.c
 *
 *  Created on: Dec 1, 2025
 *      Author: gryet
 */

static lfs_file_t CurrentFile;

//Init QSPI
HAL_StatusTypeDef LOG_INIT() {
	return CSP_QUADSPI_Init();
}

HAL_StatusTypeDef LOG_CLEAR() {
	return CSP_QSPI_Erase_Chip();
}

HAL_StatusTypeDef LOG_START(const char* fName) {
	//Format and attach flash
	if (stmlfs_mount(true) < 0) {
		return HAL_ERROR;
	}
	//Open File
	if (stmlfs_file_open(&CurrentFile, fName, LFS_O_WRONLY | LFS_O_CREAT) < 0) {
		return HAL_ERROR;
	}

	return HAL_OK;
}
//Use if closed and already formatted
HAL_StatusTypeDef LOG_RESTART() {
	return stmlfs_mount(false) < 0 ? HAL_ERROR: HAL_OK;
}

HAL_StatusTypeDef LOG_DATA(const char* data) {
	uint16_t dataLen = strlen(data);
	//Write and check for errors
	if (stmlfs_file_write(&CurrentFile, data, dataLen) == dataLen){
		return HAL_OK;
	}
	return HAL_ERROR;
}
//Close the current file
HAL_StatusTypeDef LOG_CLOSE() {
	stmlfs_fflush(&CurrentFile);
	return stmlfs_file_close(&CurrentFile) < 0 ? HAL_ERROR: HAL_OK;
}
//Dismount
HAL_StatusTypeDef LOG_END() {
	return stmlfs_unmount() < 0 ? HAL_ERROR: HAL_OK;
}

HAL_StatusTypeDef LOG_REMOVE(const char *fName) {
	return stmlfs_remove(fName) < 0 ? HAL_ERROR: HAL_OK;
}

HAL_StatusTypeDef LOG_TRANSFER_SD(const char* fName, const char* SD_fName) {
    // 1. Open Flash File
    if (stmlfs_file_open(&CurrentFile, fName, LFS_O_RDONLY) < 0) return HAL_ERROR;

    char transferBuff[moveBuffLen] = { 0 };
    int32_t bytes_read; // Variable to store actual bytes read

    // 2. Open SD File
    f_mount(&SDFatFS, (TCHAR const*) SDPath, 1);
    if (f_open(&SDFile, SD_fName, FA_CREATE_ALWAYS | FA_WRITE) != FR_OK) {
        stmlfs_file_close(&CurrentFile); // Close flash if SD fails
        return HAL_ERROR;
    }

    // 3. FIXED LOOP: Check that bytes_read is explicitly POSITIVE
    while ((bytes_read = stmlfs_file_read(&CurrentFile, transferBuff, moveBuffLen)) > 0) {

        uint32_t wbytes;
        // 4. Write only the 'bytes_read', NOT 'moveBuffLen'
        if (f_write(&SDFile, transferBuff, bytes_read, (void*) &wbytes) != 0) {
            f_close(&SDFile);
            stmlfs_file_close(&CurrentFile); // Clean up
            return HAL_ERROR;
        }

        // No need to memset 0 if we rely on bytes_read, which is faster
    }

    // 5. Cleanup: Close BOTH files
    f_close(&SDFile);
    stmlfs_file_close(&CurrentFile); // <--- Vital! Was missing before

    // Check if the loop exited due to an error (negative return) rather than EOF (0)
    if (bytes_read < 0) return HAL_ERROR;

    return HAL_OK;
}

//Old Implementation:
//HAL_StatusTypeDef LOG_TRANSFER_SD(const char* fName, const char* SD_fName) {
//	//Open file in read only. Return here if error to try not to corrupt data
//	if (stmlfs_file_open(&CurrentFile, fName, LFS_O_RDONLY) < 0) return HAL_ERROR;
//
//	char transferBuff[moveBuffLen] = { 0 };
//
//	f_mount(&SDFatFS, (TCHAR const*) SDPath, 1);
//	f_open(&SDFile, SD_fName, FA_CREATE_ALWAYS | FA_WRITE);
//
//	while (stmlfs_file_read(&CurrentFile, transferBuff, moveBuffLen)) {
//		//Write to SD Card
//		uint32_t wbytes;
//		if (f_write(&SDFile, transferBuff, moveBuffLen, (void*) &wbytes) != 0) {
//			return HAL_ERROR;
//		}
//
//		//printf(transferBuff);
//		memset(transferBuff,0,moveBuffLen);
//	}
//
//	if (f_close(&SDFile) != 0) return HAL_ERROR;
//
//	return HAL_OK;
//}


