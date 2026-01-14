#include "main.h"
#include <stdbool.h>

#ifndef BOARD_H
#define BOARD_H

//Pyro Defines
#define pyroOpenTime 	1000 //ms

#define battThreshold	6.5  //V
#define minThreshold	2.0	 //Voltage where battery is considered disconnected
#define ADC_TO_VOLTAGE	((3.3*127)/(27*4095))
#define CONT_THRESH		3.4 //V

#define checkVoltage	1
#define MAX_CAM_TIME	480000 //Max camera on time in ms, outside this camera will automatically disable

//Buzzer Defines
#define TIM_FREQ 90000000
#define COUNTER_L  1000 //Cycles for counter
extern TIM_HandleTypeDef htim1;

//Typedefs
typedef struct {
	//Bool for pulse
	bool status;

	uint32_t startTime;
	uint32_t length;
} pulseTimerTypeDef;

typedef enum {
	LED_GREEN,
	LED_YELLOW,
	LED_RED,
} LED_COLOR_TypeDef;

typedef struct {

	bool cont_PY1;
	bool cont_PY2;
	bool cont_PY3;

	bool pyro_fired;

	float mainBattV; //V

	bool cam_enabled;
	bool cam_lockout;
	uint32_t cam_StartTime;

	bool sd_inserted;

	bool rf_busy;

	pulseTimerTypeDef buzzerTimer;
	pulseTimerTypeDef ledTimer;

} mavBoardTypedef;

extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;

//Play wakeup sequence and ensure battery is charged
void boardInit(mavBoardTypedef* board);
//Update voltage sensors on board
void boardUpdate(mavBoardTypedef* board);
//Check whether voltage is under threshold
void boardCheckVoltage(mavBoardTypedef* board);
//Fire Pyro Channel
void firePyro(mavBoardTypedef* board, uint8_t channel);
//Enable/Disable Recording
void cameraEnable(mavBoardTypedef* board);
void cameraDisable(mavBoardTypedef* board);

//Generate non-blocking on-off pulse
void initPulse(pulseTimerTypeDef *timer, uint32_t length_ms);
void updatePulse(pulseTimerTypeDef *timer);

//Reccomend 2000-5000 Hz
HAL_StatusTypeDef buzzerStart(uint16_t freq_Hz);
HAL_StatusTypeDef buzzerStop();
//Pulsed Buzzer
void buzzerPulse(uint16_t freq_Hz, pulseTimerTypeDef *timer);

void LED_Set(LED_COLOR_TypeDef color, FlagStatus state); //On = true, off = false
void LED_Pulse(LED_COLOR_TypeDef color, pulseTimerTypeDef *timer);


/*
 * To include:
 * 2. All raw contunity data (seperate function)
 * 3. LED/Buzzer functions
 * 4. Camera Enable/Disable
 * 5. Pyro Enable
 * 5. Board Startup
 * */





#endif //BOARD_H
