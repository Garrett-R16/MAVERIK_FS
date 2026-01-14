#include <math.h>
#include "../../Interface/SPI_FUNCTIONS.h"

#ifndef ICM_42688_P_H
#define ICM_42688_P_H

//--------------REGISTERS--------------

#define TEMP_DATA1 				0x1D
#define TEMP_DATA0 				0x1E

#define ACCEL_DATA_X1 			0x1F
#define ACCEL_DATA_X0 			0x20
#define ACCEL_DATA_Y1 			0x21
#define ACCEL_DATA_Y0 			0x22
#define ACCEL_DATA_Z1 			0x23
#define ACCEL_DATA_Z0 			0x24

#define GYRO_DATA_X1 			0x25
#define GYRO_DATA_X0 			0x26
#define GYRO_DATA_Y1			0x27
#define GYRO_DATA_Y0			0x28
#define GYRO_DATA_Z1			0x29
#define GYRO_DATA_Z0 			0x2A

#define FIFO_CONFIG				0x16
#define FIFO_CONFIG1			0x5F
#define FIFO_COUNTH				0x2E

#define PWR_MGMT0 				0x4E

#define REG_BANK_SEL			0x76

#define ACCEL_CONFIG0			0x50
#define GYRO_CONFIG0			0x4F

//For setting anti-aliasing filter

#define ACCEL_CONFIG_STATIC2 	0x03
#define ACCEL_CONFIG_STATIC3 	0x04
#define ACCEL_CONFIG_STATIC4 	0x05

#define GYRO_CONFIG_STATIC3		0x0C
#define GYRO_CONFIG_STATIC4 	0x0D
#define GYRO_CONFIG_STATIC5 	0x0E

#define ICM_42688_P_WHO_AM_I	0x75

//-------------------------------------

//--------------OTHER--------------

#define DEVICE_NAME 			0x47
#define TEMP_CONSTANT			132.48f //lsb/C
#define TEMP_OFFSET				25.0f

#define EN_FIFO_HIRES			0x13 //Enables Gyro and Accel FIFO, and sets in in hi res (20 bit) mode
#define STREAM_TO_FIFO_MODE		0x1

#define FIFO_HIRES_PKT_LEN

//Selecting register banks
#define ICM_BANK_0				0b000
#define ICM_BANK_1				0b001
#define ICM_BANK_2				0b010


//-------------------------------------

typedef struct {
	//SPI Handle
	SPI_OBJ SPI_DEVICE;

	float gyro[3]; 	//deg/s in x, y, z
	float accel[3]; //m/s^2 in x, y, z
	float temp; 	//deg C

	float gyroFifo[6][3];
	float accelFifo[6][3];
	int num_packets; //Tracks number of updated packets in FIFO Buffer

	float accelFSR; //in m/s^2
	float gyroFSR;	//in deg/s

	uint8_t errors; //recoding the number of errors

} ICM_42688_P;

//Typedefs for settings
typedef enum {
	ImuODR_32kHz	= 0b0001,
	ImuODR_16kHz  	= 0b0010,
	ImuODR_8kHz  	= 0b0011,
	ImuODR_4kHz  	= 0b0100,
	ImuODR_2kHz		= 0b0101,
	ImuODR_1kHz		= 0b0110,
	ImuODR_500Hz	= 0b1111,
	ImuODR_200Hz	= 0b0111,
	ImuODR_100Hz	= 0b1000

} ODRTypeDef;

typedef enum {
	g_16		= 0b000,
	g_8			= 0b001,
	g_4			= 0b010,
	g_2			= 0b011
} AccelFSRTypeDef;

typedef enum {
	dps_2000	= 0b000,
	dps_1000	= 0b001,
	dps_500		= 0b010,
	dps_250		= 0b011,
	dps_125		= 0b100,
	dps_62_5	= 0b101,
	dps_31		= 0b110,
	dps_15		= 0b111
} GyroFSRTypeDef;

//Initialize SPI parameters for object
void ICM_42688_SPI_INIT(ICM_42688_P *dev, SPI_HandleTypeDef *SPI_Handle, GPIO_TypeDef* port, uint16_t pin);
//Check if device is connected and actually initialize
void ICM_42688_INIT(ICM_42688_P *dev, ODRTypeDef accelODR, AccelFSRTypeDef accelFSR, ODRTypeDef gyroODR, GyroFSRTypeDef gyroFSR);

//Pull and update Accel and Gyro
void ICM_updateAccelGyro(ICM_42688_P *dev);
//Enable temperature sensor
void ICM_LOW_ENABLE_TEMP(ICM_42688_P *dev);
//Update temperature in object
void ICM_UPDATE_TEMP(ICM_42688_P *dev);
//Sets bandwidth for both accel and gyro AAF.
//Delt is the code corresponding to the desired bandwidth. This can be viewed on page 28 of the datasheet here: https://product.tdk.com/system/files/dam/doc/product/sensor/mortion-inertial/imu/data_sheet/ds-000347-icm-42688-p-v1.6.pdf
void ICM_SET_AAF_BW(ICM_42688_P *dev, uint8_t delt);

//To be added later if I feel like it
//Enables FIFO Buffer for both accel and gyro
void ICM_ENABLE_FIFO(ICM_42688_P *dev);
//Streams to FIFO Buffer
void ICM_STREAM_TO_FIFO(ICM_42688_P *dev);
//Performs moving average on FIFO data given window size (window size must be less 6 - max FIFO packets)
void ICM_MA_FIFO(ICM_42688_P *dev, int window);

#endif
