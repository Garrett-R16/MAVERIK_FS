#include <math.h>
#include "../../Interface/SPI_FUNCTIONS.h"

#ifndef LPS22HBTR_H
#define LPS22HBTR_H

//--------------REGISTERS--------------

//Pressure
#define outXL 		0x28
#define outL 		0x29
#define outH 		0x2A

#define refXL 		0x15
#define refL 		0x16
#define refH 		0x17

//Temperature
#define t_outL	 	0x2B
#define t_outH		0x2C

//misc
#define CTRL_REG1 	0x10
#define CTRL_REG2 	0x11 //Need to be able to disable I2C
#define STATUS 		0x27 //READ LSB, if LSB = (1) THEN NEW DATA!

#define WHO_AM_I 	0x0f //who am I?

#define int_config 	0x0B

//Number of samples for calculating reference height
#define REF_H_SAMPLES 20

//-------------------------------------

//--------------CONSTANTS--------------

#define scaling	 	4096 //mb
#define devName 	0xB1 //for checking if device exists

//-------------------------------------

//Register value based on update rate
typedef enum {
	BaroODR_10Hz    = 0b00100000,
	BaroODR_25Hz    = 0b00110000,
	BaroODR_50Hz    = 0b01000000,
	BaroODR_75Hz   	= 0b01010000
} BaroODRTypeDef;

typedef struct {
	SPI_OBJ SPI_DEVICE;

	float height;		//in m
	float ref_height;	//in m
	float temp;			//in deg C

	uint8_t errors;
} LPS22HBTR;


void LPS22HBTR_INIT(LPS22HBTR *dev, BaroODRTypeDef updateRate, SPI_HandleTypeDef *SPI_Handle, GPIO_TypeDef* port, uint16_t pin);

//Sets the reference height to find current height
void LPS22HBTR_Set_Ref_Height(LPS22HBTR *dev);

void LPS22HBTR_Height(LPS22HBTR *dev);
void LPS22HBTR_Temp(LPS22HBTR *dev);

float LPS22HBTR_GetPressure(LPS22HBTR *dev);

#endif
