#include "sx126x_hal.h"

#include <stdio.h>
//Implementation of HAL functions


sx126x_hal_status_t sx126x_hal_write( const void* context,
		const uint8_t* command, const uint16_t command_length,
		const uint8_t* data, const uint16_t data_length )
	{

	const sx126x_hal_context_t* contextcasted=(const sx126x_hal_context_t*) context;
	int wait=0;
	while(HAL_GPIO_ReadPin(contextcasted->busyPort, contextcasted->busyPin)){
		HAL_Delay(1);
		wait++;
		if(wait>=1500){
			printf("module busy\n");
			return SX126X_HAL_STATUS_ERROR;
		}
	}

	HAL_GPIO_WritePin(contextcasted->csPort, contextcasted->csPin, GPIO_PIN_RESET); //verify pin polarity
	HAL_StatusTypeDef iserr=0;
	iserr=HAL_SPI_Transmit(contextcasted->spiHandle, command, command_length, 1000);
	if(iserr==HAL_ERROR){
		return SX126X_HAL_STATUS_ERROR;
	}

	if (data_length != 0) {

		while(HAL_SPI_GetState(contextcasted->spiHandle)!=HAL_SPI_STATE_READY);

		iserr=HAL_SPI_Transmit(contextcasted->spiHandle, data, data_length, 1000);
		if(iserr==HAL_ERROR){
			return SX126X_HAL_STATUS_ERROR;
		}

	}

	while(HAL_SPI_GetState(contextcasted->spiHandle)!=HAL_SPI_STATE_READY);
	HAL_GPIO_WritePin(contextcasted->csPort, contextcasted->csPin, GPIO_PIN_SET);

	return SX126X_HAL_STATUS_OK;
}

sx126x_hal_status_t sx126x_hal_read( const void* context, const uint8_t* command, const uint16_t command_length,
                                     uint8_t* data, const uint16_t data_length ){
	const sx126x_hal_context_t* contextcasted=(const sx126x_hal_context_t*) context;
	int wait=0;
	while(HAL_GPIO_ReadPin(contextcasted->busyPort, contextcasted->busyPin)){
		HAL_Delay(1);
		wait++;
		if(wait>=1500){
			return SX126X_HAL_STATUS_ERROR;
		}
	}
	HAL_StatusTypeDef iserr=0;
	HAL_GPIO_WritePin(contextcasted->csPort, contextcasted->csPin, GPIO_PIN_RESET);
	iserr=HAL_SPI_Transmit(contextcasted->spiHandle, command, command_length, 1000);
	if(iserr==HAL_ERROR){
			return SX126X_HAL_STATUS_ERROR;
	}
	while(HAL_SPI_GetState(contextcasted->spiHandle)!=HAL_SPI_STATE_READY);
	iserr=HAL_SPI_Receive(contextcasted->spiHandle, data, data_length, 1000);
	if(iserr==HAL_ERROR){
			return SX126X_HAL_STATUS_ERROR;
	}
	while(HAL_SPI_GetState(contextcasted->spiHandle)!=HAL_SPI_STATE_READY);
	HAL_GPIO_WritePin(contextcasted->csPort, contextcasted->csPin, GPIO_PIN_SET);
	return SX126X_HAL_STATUS_OK;

}


sx126x_hal_status_t sx126x_hal_reset( const void* context ){
//	const sx126x_hal_context_t* contextcasted=(const sx126x_hal_context_t*) context;
//	HAL_GPIO_WritePin(contextcasted->rstGpioPort, contextcasted->rstGpioPin, GPIO_PIN_RESET);
//	HAL_Delay(10);
//	HAL_GPIO_WritePin(contextcasted->rstGpioPort, contextcasted->rstGpioPin, GPIO_PIN_SET);
	return SX126X_HAL_STATUS_ERROR;
}

sx126x_hal_status_t sx126x_hal_wakeup( const void* context ){
	const sx126x_hal_context_t* contextcasted=(const sx126x_hal_context_t*) context;
	HAL_GPIO_WritePin(contextcasted->csPort, contextcasted->csPin, GPIO_PIN_RESET);
	HAL_Delay(10); //jumpscare the radio
	HAL_GPIO_WritePin(contextcasted->csPort, contextcasted->csPin, GPIO_PIN_SET);
	return SX126X_HAL_STATUS_OK;
}
