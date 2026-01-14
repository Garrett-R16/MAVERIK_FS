#include "MMC5983MA.h"

//Initialize SPI parameters for object
void MMC5983MA_SPI_INIT(MMC5983MA *dev, SPI_HandleTypeDef *SPI_Handle, GPIO_TypeDef* port, uint16_t pin) {
	SPI_OBJ_INIT(&dev->SPI_DEVICE, SPI_Handle, port, pin);
}

//Check if device is connected and actually initialize (PRD = Periodic Reset)
void MMC5983MA_INIT(MMC5983MA *dev, MagBWTypeDef BW, MagODRTypeDef ODR, PRD_SetTypeDef PRD) {
	dev->errors = 0;

	uint8_t checkDevice;

	dev->errors += readMem(&dev->SPI_DEVICE, MMC5983MA_WHOAMI, &checkDevice);

	if (checkDevice != MMC5983MA_NAME) {
		dev->errors = 255;
	} else {
		//Enable  auto set/reset
		dev->errors += writeMem(&dev->SPI_DEVICE, I_CTRL0, SET_CTRL0);
		HAL_Delay(100);
		//Sets Bandwidth
		dev->errors += writeMem(&dev->SPI_DEVICE, I_CTRL1, BW);

		//Sets PRD_SET and ODR and by default enables both. See other functions for disabling PRD_Set
		uint8_t setCTRL2 = (1 << 8) | ((PRD << 4) | ((1 << 3) | ODR));
		dev->errors += writeMem(&dev->SPI_DEVICE, I_CTRL2, setCTRL2);

		dev->ODR = ODR;
		dev->PRD = PRD;
	}
}

//Update Magnetic Measurements
void MMC_UPDATE_MAG(MMC5983MA *dev) {
	uint8_t data[7];

	dev->errors += readMultiple(&dev->SPI_DEVICE, MAG_XOUT_0, data, 7);

	//X (8 is subtracted because range is +/- 8g
	dev->field[0] = (float) ((int32_t) ((data[0] << 10) | ((data[1] << 2)) | (data[6] >> 6))) / MAG_SCALE - 8;
	//Y
	dev->field[1] = (float) ((int32_t) ((data[2] << 10) | ((data[3] << 2)) | ((data[6] >> 4) & 0x03))) / MAG_SCALE - 8;
	//Z
	dev->field[2] = (float) ((int32_t) ((data[4] << 10) | ((data[5] << 2)) | ((data[6] >> 2) & 0x03))) / MAG_SCALE - 8;

}
