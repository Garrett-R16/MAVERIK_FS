#include <Interface/SPI_FUNCTIONS.h>

//Initialize an SPI Object
void SPI_OBJ_INIT(SPI_OBJ *dev, SPI_HandleTypeDef *SPI_Handle, GPIO_TypeDef* port, uint16_t pin) {
	dev->SPI_Handle = SPI_Handle;
	dev->port = port;
	dev->pin = pin;
}

//Write to Memory
HAL_StatusTypeDef writeMem(SPI_OBJ *dev, uint8_t address, uint8_t message) {
	uint8_t mem_bytes[] = {address, message};
	//Pull CS low
	HAL_GPIO_WritePin(dev->port, dev->pin, RESET);
	//send message
	HAL_StatusTypeDef status = HAL_SPI_Transmit(dev->SPI_Handle, mem_bytes, 2, HAL_MAX_DELAY);
	//Pull CS high
	HAL_GPIO_WritePin(dev->port, dev->pin, SET);

	return status;
}

//address must be modifiable, and be the start address of the read
HAL_StatusTypeDef readMultiple(SPI_OBJ *dev, uint8_t address, uint8_t* recieve, uint8_t bytes) {
	//Set operation to read
	address |= (1 << 7);
	uint8_t data[bytes + 1];

	//lower CS
	HAL_GPIO_WritePin(dev->port, dev->pin, RESET);
	//transmit and receive address
	HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(dev->SPI_Handle, &address, data, bytes + 1, HAL_MAX_DELAY);
	//raise CS
	HAL_GPIO_WritePin(dev->port, dev->pin, SET);

	//removing first, because it'll be all zeros (transmit doesn't start until first receive)
	for(int i = 0; i < bytes; i++) {
		recieve[i] = data[i + 1];
	}

	return status;
}

//Read single byte
HAL_StatusTypeDef readMem(SPI_OBJ *dev, uint8_t address, uint8_t *recieveData) {
	uint8_t message = (address | (1 << 7));

	HAL_GPIO_WritePin(dev->port, dev->pin, RESET);

	HAL_StatusTypeDef status = HAL_SPI_Transmit(dev->SPI_Handle, &message, 1, HAL_MAX_DELAY);
	status |= HAL_SPI_Receive(dev->SPI_Handle, recieveData, 1, HAL_MAX_DELAY);

	HAL_GPIO_WritePin(dev->port, dev->pin, SET);

	return status;
}
