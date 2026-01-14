#include "W25Qxx.h"
#include "fatfs.h"
#include "stm32f4xx.h"

#ifndef LOG_H
#define LOG_H

#define moveBuffLen 30

//Init QSPI
HAL_StatusTypeDef LOG_INIT();
HAL_StatusTypeDef LOG_CLEAR();
HAL_StatusTypeDef LOG_START(const char* fName);
//Use if closed and already formatted
HAL_StatusTypeDef LOG_RESTART();
HAL_StatusTypeDef LOG_DATA(const char* data);
//Close the current file
HAL_StatusTypeDef LOG_CLOSE();
//Dismount
HAL_StatusTypeDef LOG_END();

HAL_StatusTypeDef LOG_REMOVE(const char *fName);
//TO be implemented
HAL_StatusTypeDef LOG_TRANSFER_SD(const char* fName, const char* SD_fName);

#endif
