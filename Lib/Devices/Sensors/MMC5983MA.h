#include "../../Interface/SPI_FUNCTIONS.h"

#ifndef MMC5983MA_H
#define MMC5983MA_H

//--------------REGISTERS--------------

#define MAG_XOUT_0 			0x00
#define MAG_XOUT_1 			0x01
#define MAG_YOUT_0 			0x02
#define MAG_YOUT_1  		0x03
#define MAG_ZOUT_0 			0x04
#define MAG_ZOUT_1 			0x05
#define MAG_XYZOUT_2 	 	0x06

#define I_CTRL0 		 	0x09
#define I_CTRL1  		 	0x0A
#define I_CTRL2 		 	0x0B

#define MMC5983MA_WHOAMI 	0x2F
#define MMC5983MA_NAME	 	0x30

//--------------REGISTER STARTING VALUES--------------

#define SET_CTRL0 0x20 //Enables auto set/reset and performs reset on startup

//-------------------------------------

#define MAG_SCALE 16384

typedef enum {
	MagBW_100Hz = 0b00000000,
	MagBW_200Hz = 0b00000001,
	MagBW_400Hz = 0b00000010,
	MagBW_800Hz = 0b00000011
} MagBWTypeDef;

typedef enum {
	MagODR_20Hz   = 0b011,
	MagODR_50Hz   = 0b100,
	MagODR_100Hz  = 0b101,
	MagODR_200Hz  = 0b110,
	MagODR_1000Hz = 0b111
} MagODRTypeDef;

//In number of cycles to reset
typedef enum {
	MagPRD_25   = 0b001,
	MagPRD_75   = 0b010,
	MagPRD_100  = 0b011,
	MagPRD_250  = 0b100,
	MagPRD_500  = 0b101,
	MagPRD_1000 = 0b110,
	MagPRD_2000 = 0b111
} PRD_SetTypeDef;

typedef struct {
	//SPI Handle
	SPI_OBJ SPI_DEVICE;

	float field[3]; 	//G in x, y, z

	MagODRTypeDef ODR;
	PRD_SetTypeDef PRD;

	uint8_t errors; //recoding the number of errors

} MMC5983MA;

void MMC5983MA_SPI_INIT(MMC5983MA *dev, SPI_HandleTypeDef *SPI_Handle, GPIO_TypeDef* port, uint16_t pin);

void MMC5983MA_INIT(MMC5983MA *dev, MagBWTypeDef BW, MagODRTypeDef ODR, PRD_SetTypeDef PRD);
void MMC_UPDATE_MAG(MMC5983MA *dev);

#endif
