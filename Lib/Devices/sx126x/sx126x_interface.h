#include "drivers/sx126x.h"
#include "drivers/sx126x_hal.h"
#include "stm32f4xx_hal.h"

#ifndef SX126X_INT
#define SX126X_INT

//Defines
#define sx126x_RxBaseAddress 0x99
#define sx126x_TxBaseAddress 0x00
#define sx126x_bufferSize 	 0xFF

#define txBufferSize 		 sx126x_RxBaseAddress
#define rxBufferSize 		 (sx126x_bufferSize - sx126x_RxBaseAddress)

//Self explanatory
sx126x_errors_mask_t sx126x_init( const void* context );

//Receive message, writes to input buffer and also gives the length of the message
uint8_t sx126x_Rx(const void* context, uint8_t* rxBuffer, uint8_t* rx_len, uint32_t timeout_uS);
//Sends message of given length
uint8_t sx126x_Tx(const void* context, uint8_t* message, uint8_t length, uint16_t timeout_uS);
//Checks if tx is successful (see error mask definition)
sx126x_errors_mask_t sx126x_checkTx(const void* context);

//Clearing buffers
sx126x_status_t sx126x_clearTxBuffer(const void* context);
sx126x_status_t sx126x_clearRxBuffer(const void* context);
sx126x_status_t sx126x_clearAllBuffer(const void* context);

#endif
