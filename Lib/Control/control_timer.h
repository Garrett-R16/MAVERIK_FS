/*
 * watchdog_timer.h
 *
 *  Created on: Nov 27, 2025
 *      Author: gryet
 */

#ifndef CONTROL_CONTROL_TIMER_H_
#define CONTROL_CONTROL_TIMER_H_

#include <stdbool.h>
#include <stdint.h>
#include "stm32f4xx_hal.h"

// --- Helper for Timing/Debounce ---
// This replaces your "check if X for Y seconds" logic
typedef struct {
	//Stores Interval Length in ms
    uint32_t length;
    //Start Time of Interval
    uint32_t startTime;
    //Record Last Interval To track loop (s)
    float dt;
    //True when condition is met (>= interval)
    bool status;
} loopTimerTypeDef;

typedef struct {
	//Stores Interval Length in ms
    uint32_t length;
    //Start Time of Interval
    uint32_t startTime;
} transTimerTypeDef;

typedef struct {
	//Stores Interval Length in ms
    uint32_t length;
    //Start Time of Interval
    uint32_t startTime;
} asyncTimerTypeDef;

//Initializes looptimer
void loopTimer_init(loopTimerTypeDef* loopTimer, uint32_t freq_hz);
//Updates looptimer status
void loopTimer_update(loopTimerTypeDef* loopTimer);

//Initializes Transition Timer
void transTimer_init(transTimerTypeDef* transTimer, uint32_t length);
//Tracks Transition Timer with condition (i.e. has to be true for x length
bool transTimer_update(transTimerTypeDef* transTimer, bool condition);
//Initialize the timer and length
void asyncTimer_init(asyncTimerTypeDef *tmr, uint32_t len_ms);
//Check whether interval has passed
bool asyncTimer_checkStatus(asyncTimerTypeDef *tmr);
//Reset the start time to current time
void asyncTimer_set(asyncTimerTypeDef *tmr);

#endif /* CONTROL_CONTROL_TIMER_H_ */
