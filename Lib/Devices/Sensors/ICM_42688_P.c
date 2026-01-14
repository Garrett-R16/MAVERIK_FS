#include "ICM_42688_P.h"

//Initialize SPI parameters for object
void ICM_42688_SPI_INIT(ICM_42688_P *dev, SPI_HandleTypeDef *SPI_Handle, GPIO_TypeDef* port, uint16_t pin) {
	SPI_OBJ_INIT(&dev->SPI_DEVICE, SPI_Handle, port, pin);
}

//Check if device is connected and actually initialize
void ICM_42688_INIT(ICM_42688_P *dev, ODRTypeDef accelODR, AccelFSRTypeDef accelFSR, ODRTypeDef gyroODR, GyroFSRTypeDef gyroFSR) {
	dev->errors = 0;

	uint8_t checkDevice;

	dev->errors += readMem(&dev->SPI_DEVICE, ICM_42688_P_WHO_AM_I, &checkDevice);

	if (checkDevice != DEVICE_NAME) {
		dev->errors = 255;
	} else {
		//set accel ODR and FSR:
		uint8_t setAccelConfig0 = (accelFSR << 5) | accelODR;
		dev->errors += writeMem(&dev->SPI_DEVICE, ACCEL_CONFIG0, setAccelConfig0);

		//set gyro ODR and FSR:
		uint8_t setGyroConfig0 = (gyroFSR << 5) | gyroODR;
		dev->errors += writeMem(&dev->SPI_DEVICE, GYRO_CONFIG0, setGyroConfig0);

		//disables temperature sensor, sets sensors to low noise mode
		uint8_t setPWRMGMT = 0b00101111;
		dev->errors += writeMem(&dev->SPI_DEVICE, PWR_MGMT0, setPWRMGMT);
		//instructed to not issue any commands for 200 uS, and gyro must be kept on for 45 ms
		HAL_Delay(50);

		//SET ACCEL AND GYRO FSR VALUE
		dev->accelFSR = (16  / pow(2, accelFSR)) * 9.81;
		dev->gyroFSR  = 2000 / pow(2, gyroFSR);
	}

}

//Pull and update Accel and Gyro (pos rotation = right hand rule)
void ICM_updateAccelGyro(ICM_42688_P *dev) {
	uint8_t data[12];

	dev->errors += readMultiple(&dev->SPI_DEVICE, ACCEL_DATA_X1, data, 12);

	//X
	dev->accel[0] = (float) (((int16_t) ((data[0] << 8) | data[1]))	/ 32768.0f) * dev->accelFSR;
	dev->gyro[0]  =	(float) (((int16_t) ((data[6] << 8) | data[7])) / 32768.0f) * dev->gyroFSR;
	//Y
	dev->accel[1] = (float) (((int16_t) ((data[2] << 8) | data[3])) / 32768.0f) * dev->accelFSR;
	dev->gyro[1]  =	(float) (((int16_t) ((data[8] << 8) | data[9])) / 32768.0f) * dev->gyroFSR;
	//Z
	dev->accel[2] = (float) (((int16_t) ((data[4] << 8) | data[5]))   / 32768.0f) * dev->accelFSR;
	dev->gyro[2]  =	(float) (((int16_t) ((data[10] << 8) | data[11])) / 32768.0f) * dev->gyroFSR;

}

//Enable temperature sensor
void ICM_LOW_ENABLE_TEMP(ICM_42688_P *dev) {
	uint8_t setPWRMGMT = 0b00001111;
	dev->errors += writeMem(&dev->SPI_DEVICE, PWR_MGMT0, setPWRMGMT);
}

//Update temperature in object
void ICM_UPDATE_TEMP(ICM_42688_P *dev) {
	uint8_t data[2];
	dev->errors += readMultiple(&dev->SPI_DEVICE, TEMP_DATA1, data, 2);

    // This line is the fix: cast the bits to (int16_t)
    // This correctly turns 0xF1EF (61935) into -3601
	int16_t raw_temp_signed = (int16_t)((data[0] << 8) | data[1]);

    // Correct formula: (-3601 / 132.48) + 25 = -27.18 + 25 = -2.18 °C
	dev->temp = ( (float)raw_temp_signed / TEMP_CONSTANT ) + TEMP_OFFSET;
}

// Old Version, which idt works for some reason
//void ICM_UPDATE_TEMP(ICM_42688_P *dev) {
//	uint8_t data[2];
//	dev->errors += readMultiple(&dev->SPI_DEVICE, TEMP_DATA1, data, 2);
//
//	dev->temp = (float) ((data[0] << 8) | data[1]) / TEMP_CONSTANT;
//}

//Returns bitshift value for setting anti-aliasing filter
static uint8_t get_aaf_bitshift(uint8_t delt) {
    if (delt < 1)  return 0;  // Invalid
    if (delt == 1) return 15;
    if (delt == 2) return 13;
    if (delt == 3) return 12;
    if (delt == 4) return 11;
    if (delt <= 6) return 10;
    if (delt <= 9) return 9;
    if (delt <= 13) return 8;
    if (delt <= 18) return 7;
    if (delt <= 26) return 6;
    if (delt <= 36) return 5;
    if (delt <= 52) return 4;
    return 3; // delt 53-63
}

void ICM_SET_AAF_BW(ICM_42688_P *dev, uint8_t delt) {
    if (delt > 63) delt = 63; // Clamp to max
    if (delt < 1) delt = 1;   // Clamp to min

    uint16_t deltSqr = delt * delt;
    uint8_t bitShift = get_aaf_bitshift(delt);

    //ACCEl CONFIG
    // 1. Switch to Bank 2, because the accel config static is in there
    dev->errors += writeMem(&dev->SPI_DEVICE, REG_BANK_SEL, ICM_BANK_2);

    // 2. Configure ACCEL_AAF_DELT (Reg 0x03, Bits 6:1)
    uint8_t regVal = 0;
    dev->errors += readMem(&dev->SPI_DEVICE, ACCEL_CONFIG_STATIC2, &regVal);


    // Clear bits 6:1 and set new DELT (delt is shifted left by 1)
    regVal &= ~0x7E;
    regVal |= ((delt << 1) & 0x7E);
    dev->errors += writeMem(&dev->SPI_DEVICE, ACCEL_CONFIG_STATIC2, regVal);

    // 3. Configure ACCEL_AAF_DELTSQR (Low byte at 0x04)
    dev->errors += writeMem(&dev->SPI_DEVICE, ACCEL_CONFIG_STATIC3, (uint8_t)(deltSqr & 0xFF));

    // 4. Configure ACCEL_AAF_DELTSQR (High bits) and BITSHIFT (Reg 0x05)
    // Reg 0x05: Bits 7:4 = BITSHIFT, Bits 3:0 = DELTSQR[11:8]
    uint8_t highByte = ((bitShift << 4) & 0xF0) | ((deltSqr >> 8) & 0x0F);
    dev->errors += writeMem(&dev->SPI_DEVICE, ACCEL_CONFIG_STATIC4, highByte);

    //SETTING GYRO
	dev->errors += writeMem(&dev->SPI_DEVICE, REG_BANK_SEL, ICM_BANK_1);
    // 1. Configure GYRO_AAF_DELT (Reg 0x0C, Bits 5:0)
	dev->errors += readMem(&dev->SPI_DEVICE, GYRO_CONFIG_STATIC3, &regVal);

	// Clear bits 5:0 and set new DELT
	regVal &= ~0x3F;
	regVal |= (delt & 0x3F);
	dev->errors += writeMem(&dev->SPI_DEVICE, GYRO_CONFIG_STATIC3, regVal);

	// 2. Configure GYRO_AAF_DELTSQR (Low byte at 0x0D)
	dev->errors += writeMem(&dev->SPI_DEVICE, GYRO_CONFIG_STATIC4, (uint8_t)(deltSqr & 0xFF));

	// 3. Configure GYRO_AAF_DELTSQR (High bits) and BITSHIFT (Reg 0x0E)
	// Reg 0x0E: Bits 7:4 = BITSHIFT, Bits 3:0 = DELTSQR[11:8]
	highByte = ((bitShift << 4) & 0xF0) | ((deltSqr >> 8) & 0x0F);
	dev->errors += writeMem(&dev->SPI_DEVICE, GYRO_CONFIG_STATIC5, highByte);

	// 4. Switch back to Bank 0 (Default)
	dev->errors += writeMem(&dev->SPI_DEVICE, REG_BANK_SEL, ICM_BANK_0);
}


//FUNCTIONS BELOW HERE ARE NOT FINISHED

void ICM_ENABLE_FIFO(ICM_42688_P *dev) {
	//Enable FIFO
	dev->errors += writeMem(&dev->SPI_DEVICE, FIFO_CONFIG1, EN_FIFO_HIRES);
	//Start streaming to FIFO
	dev->errors += writeMem(&dev->SPI_DEVICE, FIFO_CONFIG, STREAM_TO_FIFO_MODE);
}


