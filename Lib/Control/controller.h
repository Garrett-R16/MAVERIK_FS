#include "../Devices/servo.h"
#include "../Nav/math_helpers.h"
#include "arm_math.h"

extern TIM_HandleTypeDef htim2;

#ifndef CONTROLLER_H
#define CONTROLLER_H

//TVC Defines
#define SERVO_X1_TIM 	&htim2
#define SERVO_X1_CH 	TIM_CHANNEL_1
#define SERVO_X1_CENTER 51.0

#define SERVO_Y1_TIM 	&htim2
#define SERVO_Y1_CH 	TIM_CHANNEL_4
#define SERVO_Y1_CENTER 44.0

#define TVC_ANG_TO_SERVO 3.94

//Max TVC Range
#define TVC_RANGE_DEG	4.25

typedef struct {
    // --- Gains ---
    float32_t kp;
    float32_t ki;
    float32_t kd;

    // --- Limits ---
    float32_t int_max; // Max integral value (Anti-windup)

    // --- State (Memory) ---
    float32_t cmd_out;
    float32_t integral_sum;

} PID_TypeDef;

//Initialize and cetner TVC mount
void TVC_INIT();

//Command servo x and y (in degrees
void TVC_CMD(float32_t x_deg, float32_t y_deg);

//Initialize PID Object with input parameters
void PID_Init(PID_TypeDef* PID, float32_t kp, float32_t ki, float32_t kd, float32_t int_max);
//Update PID term using error
void PID_Update(PID_TypeDef* PID, float32_t err, float32_t d_err, float32_t dt);
//Input normalized desired vector, estimated current state, and get out the q_err term
void get_q_err(const float32_t* v_des, const float32_t* q_est, float32_t* q_err);

#endif
