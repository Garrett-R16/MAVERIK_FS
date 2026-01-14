#include "servo.h"
//Made for MG92B servos, but should work for others

static float stringToFloat (const char* message) {
	char *endptr;
	float val = strtof(message, &endptr);

	//Check to make sure whole string parsed. else not entirely float
	if (*endptr != '\0') {
		val = -999;
	}
	return val;
}

//Center is servo center (where horn is 90 deg) in DEGREES
bool servo_attach(ServoTypeDef *servo, float center, TIM_HandleTypeDef *timer, uint8_t channel) {
	//If outside bounds, return error (to not break servo)
	if (center > SERVO_RANGE_DEG || center < 0) {
		return false;
	} else {
		servo->timer 	= timer;
		servo->channel 	= channel;
		servo->center 	= center;

		//NEED CODE FOR COMMANDING CENTER HERE!!!
		servo_w_raw_angle(servo, servo->center);

		if (HAL_TIM_PWM_Start(servo->timer, servo->channel) == HAL_OK) {
			return true;
		} else {
			return false;
		}
	}
}

bool servo_w_offset_angle(ServoTypeDef *servo, float angle) {
	return servo_w_raw_angle(servo, angle + servo->center);
}

bool servo_w_raw_angle(ServoTypeDef *servo, float angle) {
	//Calculating commanded angle in counts:
	uint16_t scaled = (uint16_t) ((angle / SERVO_RANGE_DEG) * (MAX_ANGLE_US - MIN_ANGLE_US)) + MIN_ANGLE_US;
	return servo_w_micro(servo, scaled);
}

bool servo_w_micro(ServoTypeDef *servo, uint16_t micros) {
	bool status = true;

	//Check whether input angle is within the range
	if (micros > MAX_ANGLE_US) {
		micros = MAX_ANGLE_US;
		status = false;
	} else if (micros < MIN_ANGLE_US) {
		micros = MIN_ANGLE_US;
		status = false;
	}

	//Write to the PWM Channel
	__HAL_TIM_SET_COMPARE(servo->timer, servo->channel, micros);

	return status;
}

void servo_home(ServoTypeDef *servo) {
	bool homeActive = true;
	while (homeActive) {
		printf("Enter Servo angle w/o whitespace\n");

		//Wait for message
		while(UserBuffer[0] == '\0');
		printf("Message recieved\n");

		float angle = stringToFloat((char*)UserBuffer);

		if (angle != -999) {
			printf("Commanding angle: %f", angle);
			servo_w_raw_angle(servo, angle);
		} else {
			printf("not an angle\n");
		}

		printf("Continue? (y/n)\n");
		//Clear Buffer
		memset(UserBuffer, '\0', 32);

		//Wait for message
		while(UserBuffer[0] == '\0');

		if (commsRecieveCmp("n")){
			homeActive = false;
			printf("exiting\n");
		}
		//Clear Buffer
		memset(UserBuffer, '\0', 32);
		HAL_Delay(100);
	}
}

