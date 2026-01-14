#include <stdbool.h>
#include "stm32f4xx_hal.h"
#include "../Interface/SPI_FUNCTIONS.h"
#include "../Interface/serial_read.h"

#ifndef SERVO_H
#define SERVO_H

/*
 * Todo:
 * 1. Finish Implementing functions
 * 2. Is there an analogous printf function? Or should I stick with my comms function and an include flag
 * 3. Test implementation (can I actually write to the servo)
 * 4. Find the actuall range of the servo, b/c 97 probably aint accurate (but it could be tho)
 *
 * */

#define SERVO_HOME_EN 1

//Made for MG92B Servos, but should work for others

#define MIN_ANGLE_US 	1000 	//Smallest Angle in uS
#define MAX_ANGLE_US	2000 	//Max Angle in uS
#define SERVO_RANGE_DEG	90   	//deg (servo total range)

//**note: may be able to get more range out of MG92Bs, but I did not find it worth the effort

typedef struct {
	TIM_HandleTypeDef *timer;
	uint8_t channel; //timer channel

	float center; //Center of rotation, degrees
} ServoTypeDef;

//Initializes servo object with corresponding timer and channel number, and then commands the servo to the center position
//The center is assumed to be in degrees, and is used in the servo_w_offset_angle function
bool servo_attach(ServoTypeDef *servo, float center, TIM_HandleTypeDef *timer, uint8_t channel);

//Functions for setting servo angles
//**IMPORTANT NOTE** FUNCTIONS WILL RETURN FALSE IF INPUT ANGLE IS UNREACHABLE. IF UNREACHABLE, THE NEXT CLOSEST ANGLE WILL BE COMMANDED

//Function takes in servo object (must be initialized) and offset angle to command to servo
//Commanded angle = servo.center + angle
bool servo_w_offset_angle(ServoTypeDef *servo, float angle);

//Function takes in servo object (must be initialized) and directly commands angle (from zero)
bool servo_w_raw_angle(ServoTypeDef *servo, float angle);

//Function takes in servo object (must be initialized) and directly commands angle (from zero)
bool servo_w_micro(ServoTypeDef *servo, uint16_t micros);

//Function prompts user to enter in an angle to command to the servo to allow for quickly checking different servo angles in order to find the correct center for the servo
//Function will continue looping until the user commands an exit.
void servo_home(ServoTypeDef *servo);

#endif
