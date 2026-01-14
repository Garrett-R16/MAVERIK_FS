#include <Control/control_timer.h>

void loopTimer_init(loopTimerTypeDef* loopTimer, uint32_t freq_hz) {
	loopTimer->length = 1000 / freq_hz;
	loopTimer->startTime = HAL_GetTick();
	loopTimer->status = false;
	loopTimer->dt = 0;
}

void loopTimer_update(loopTimerTypeDef* loopTimer) {
	uint32_t curr_delta = HAL_GetTick() - loopTimer->startTime;


	if(curr_delta >= loopTimer->length) {
		loopTimer->startTime += loopTimer->length;
		loopTimer->dt = (float) curr_delta / 1000;
		loopTimer->status = true;
	} else {
		loopTimer->status = false;
	}
}

void transTimer_init(transTimerTypeDef* transTimer, uint32_t length) {
	transTimer->length = length;
	transTimer->startTime = 0;
}

bool transTimer_update(transTimerTypeDef* transTimer, bool condition) {
	uint32_t currentTime = HAL_GetTick();
	bool status = false;

	if (condition) {
		if(transTimer->startTime == 0) {
			transTimer->startTime = currentTime;
		} else if((currentTime - transTimer->startTime) >= transTimer->length) {
			transTimer->startTime = 0;
			status = true;
		}
	} else {
		transTimer->startTime = 0;
	}

	return status;
}

void asyncTimer_init(asyncTimerTypeDef *tmr, uint32_t len_ms) {
	tmr->startTime = HAL_GetTick();
	tmr->length    = len_ms;
}

bool asyncTimer_checkStatus(asyncTimerTypeDef *tmr) {
	return (HAL_GetTick() - tmr->startTime) > tmr->length;
}

void asyncTimer_set(asyncTimerTypeDef *tmr) {
	tmr->startTime = HAL_GetTick();
}
