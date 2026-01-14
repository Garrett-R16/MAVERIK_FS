#include "LPS22HBTR.h"

//data rate is data update rate, in hz
void LPS22HBTR_INIT(LPS22HBTR *dev, BaroODRTypeDef updateRate, SPI_HandleTypeDef *SPI_Handle, GPIO_TypeDef* port, uint16_t pin) {
	//Initialize SPI params
	SPI_OBJ_INIT(&dev->SPI_DEVICE, SPI_Handle, port, pin);

	dev->errors = 0;

	uint8_t checkDevice;

	dev->errors += readMem(&dev->SPI_DEVICE, WHO_AM_I, &checkDevice);

	//Checking if device is recognized
	if (checkDevice != devName) {
		dev->errors = 255;
	} else {

		uint8_t setCTRL1 = updateRate;
		uint8_t setCTRL2 = 0b00011000; //disables I2C

		//Set CTRL bit 1
		dev-> errors += writeMem(&dev->SPI_DEVICE, CTRL_REG1, setCTRL1);
		//set CTRL bit 2
		dev-> errors += writeMem(&dev->SPI_DEVICE, CTRL_REG2, setCTRL2);
	}

	//Set Reference Height
	dev->ref_height = 0.0f;
}

void LPS22HBTR_Set_Ref_Height(LPS22HBTR *dev) {
	float total_h = 0.0f;

	for(int i = 0; i < REF_H_SAMPLES; i++) {
		LPS22HBTR_Height(dev);
		total_h += dev->height;
		HAL_Delay(25);
	}
	dev->ref_height = total_h / REF_H_SAMPLES;
}


void LPS22HBTR_Height(LPS22HBTR *dev) {
	//equation pulled from: https://www.google.com/search?q=ft+to+meters&rlz=1C1GCEA_enUS1118US1118&oq=ft+to+meters&gs_lcrp=EgZjaHJvbWUqDAgAEEUYOxixAxiABDIMCAAQRRg7GLEDGIAEMgYIARAGGEAyBwgCEAAYgAQyBwgDEAAYgAQyBwgEEAAYgAQyBwgFEAAYgAQyBwgGEAAYgAQyBwgHEAAYgAQyBwgIEAAYgAQyBwgJEAAYgATSAQgxNTc2ajBqN6gCALACAA&sourceid=chrome&ie=UTF-8
	dev->height = (float) (44307.7 * (1 - pow((LPS22HBTR_GetPressure(dev) / 1013.25), 0.1903))) - dev->ref_height;
}

void LPS22HBTR_Temp(LPS22HBTR *dev) {
	uint8_t readings[2];

	dev->errors += readMultiple(&dev->SPI_DEVICE, t_outL, readings, 2);

	dev->temp = (float) ((readings[1] << 8) | readings[0]) / 100;
}

//Get current pressure
float LPS22HBTR_GetPressure(LPS22HBTR *dev) {
	//pressure readings are in 3 bytes (24 total)
	uint8_t readings[3];

	dev->errors += readMultiple(&dev->SPI_DEVICE, outXL, readings, 3);

	uint32_t pressure = (readings[2] << 16) | ((readings[1] << 8) | readings[0]);

	return (float) pressure / scaling;
}
