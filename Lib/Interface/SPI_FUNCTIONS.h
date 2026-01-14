#include <stdint.h>
#include "stm32f4xx_hal.h"
#include "main.h"

#ifndef SPI_FUNCTIONS_H
#define SPI_FUNCTIONS_H

typedef struct {

	SPI_HandleTypeDef *SPI_Handle;
	GPIO_TypeDef* port;
	uint16_t pin;

} SPI_OBJ;

void SPI_OBJ_INIT(SPI_OBJ *dev, SPI_HandleTypeDef *SPI_Handle, GPIO_TypeDef* port, uint16_t pin);

HAL_StatusTypeDef writeMem(SPI_OBJ *dev, uint8_t address, uint8_t message);
HAL_StatusTypeDef readMultiple(SPI_OBJ *dev, uint8_t address, uint8_t* recieve, uint8_t bytes);

HAL_StatusTypeDef readMem(SPI_OBJ *dev, uint8_t address, uint8_t *recieveData);

#endif
