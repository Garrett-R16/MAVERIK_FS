#include "board.h"

void boardInit(mavBoardTypedef* board) {

	//Start ADCs
	HAL_ADC_Start(&hadc1);
	HAL_ADC_Start(&hadc2);

	//Init buzz
	buzzerStart(2000);
	HAL_Delay(100);
	buzzerStop();
	HAL_Delay(100);
	buzzerStart(2000);
	HAL_Delay(100);
	buzzerStop();

	//Update board and check voltage level
	boardUpdate(board);
	initPulse(&board->buzzerTimer, 750);
	initPulse(&board->ledTimer, 750);
	board->cam_enabled = false;
	board->cam_lockout = false;
	board->cam_StartTime = 0;
	board->pyro_fired = false;
	board->rf_busy = false;

#if checkVoltage

	if (board->mainBattV < battThreshold && board->mainBattV > minThreshold) {
		LED_Set(LED_RED, SET);
		while(1);
	}

#endif
}

void boardUpdate(mavBoardTypedef* board) {

	board->cont_PY1 = ((float) HAL_ADC_GetValue(&hadc2) * ADC_TO_VOLTAGE) > CONT_THRESH;
	board->cont_PY2 = false; //No ADC lel
	board->cont_PY3 = false; //No ADC lel

	board->mainBattV = (float) HAL_ADC_GetValue(&hadc1) * ADC_TO_VOLTAGE;

	board->sd_inserted = !HAL_GPIO_ReadPin(SD_DETECT_GPIO_Port, SD_DETECT_Pin);
	board->rf_busy = HAL_GPIO_ReadPin(RF_BUSY_GPIO_Port, RF_BUSY_Pin);
}

void boardCheckVoltage(mavBoardTypedef* board) {
	//Update Measurements
	boardUpdate(board);
	//Check if main battery is within expected threshold
	if (board->mainBattV < battThreshold && board->mainBattV > minThreshold) {
		buzzerPulse(2000, &board->buzzerTimer);
		//cameraDisable(board);
		LED_Set(LED_RED, SET);
	}

	//Check that camera has not been enabled for too long
	if (((HAL_GetTick() - board->cam_StartTime) > MAX_CAM_TIME) || board->cam_lockout) {
		board->cam_lockout = true;
		cameraDisable(board);
		LED_Pulse(LED_YELLOW, &board->ledTimer);
	}
}

void firePyro(mavBoardTypedef* board, uint8_t channel) {
	switch(channel) {
	case 1:
		HAL_GPIO_WritePin(PY_G1_GPIO_Port, PY_G1_Pin, SET);
		HAL_Delay(pyroOpenTime);
		HAL_GPIO_WritePin(PY_G1_GPIO_Port, PY_G1_Pin, RESET);

		board->pyro_fired = true;
		break;
	case 2:
		HAL_GPIO_WritePin(PY_G2_GPIO_Port, PY_G2_Pin, SET);
		HAL_Delay(pyroOpenTime);
		HAL_GPIO_WritePin(PY_G2_GPIO_Port, PY_G2_Pin, RESET);
		break;
	default:
		break;
	}
}

void cameraEnable(mavBoardTypedef* board) {
	if (!board->cam_lockout) {
		HAL_GPIO_WritePin(PY_G3_GPIO_Port, PY_G3_Pin, SET);
		board->cam_enabled = true;
		board->cam_StartTime = HAL_GetTick();
	}
}

void cameraDisable(mavBoardTypedef* board) {
	HAL_GPIO_WritePin(PY_G3_GPIO_Port, PY_G3_Pin, RESET);
	board->cam_enabled = false;
}

//-----------Timer Functions-----------

//Generate non-blocking on-off pulse
void initPulse(pulseTimerTypeDef *timer, uint32_t length_ms) {
	timer->status = false;
	timer->startTime = HAL_GetTick();
	timer->length = length_ms;
}

void updatePulse(pulseTimerTypeDef *timer) {
	uint32_t elapsed = HAL_GetTick() - timer->startTime;

	if (elapsed > 2*timer->length) {
		//Reset Pulse
		timer->startTime = HAL_GetTick();
		timer->status = false;
	} else if (elapsed > timer->length) {
		//Start Off Pulse
		timer->status = true;
	}
}

//-----------Buzzer Stuff-----------

//Recc 2000-5000 Hz
HAL_StatusTypeDef buzzerStart(uint16_t freq_Hz) {
	if (freq_Hz != 0) {
		uint16_t prescaler = ((TIM_FREQ / COUNTER_L) / freq_Hz) - 1;
		__HAL_TIM_SET_PRESCALER(&htim1, prescaler);
		return HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
	} else {
		return HAL_ERROR;
	}
}

HAL_StatusTypeDef buzzerStop() {
	return HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_3);
}

//Will need to stop outside of function if desired
void buzzerPulse(uint16_t freq_Hz, pulseTimerTypeDef *timer) {
	updatePulse(timer);

	if (timer->status) {
		buzzerStart(freq_Hz);
	} else {
		buzzerStop();
	}
}

//-----------LED Stuff-----------

void LED_Set(LED_COLOR_TypeDef color, FlagStatus state) {
	//Inverted because LED is common anode
	switch(color) {
		case LED_GREEN:
			HAL_GPIO_WritePin(LED_GREEN_GPIO_Port, LED_GREEN_Pin, !state);
			break;
		case LED_YELLOW:
			HAL_GPIO_WritePin(LED_YELLOW_GPIO_Port, LED_YELLOW_Pin, !state);
			break;
		case LED_RED:
			HAL_GPIO_WritePin(LED_RED_GPIO_Port, LED_RED_Pin, !state);
			break;
		default:
			break;
	}
}

void LED_Pulse(LED_COLOR_TypeDef color, pulseTimerTypeDef *timer) {
	updatePulse(timer);

	if (timer->status) {
		LED_Set(color, SET);
	} else {
		LED_Set(color, RESET);
	}

}




