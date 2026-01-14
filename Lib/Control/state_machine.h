/*
 * To Include:
 * 1. Initialization function (inits kalman, sd, etc --> everything we need during flight
 * 2. Update State function (will change mode depending on stage of flight)
 * 3. Transition function. either happens in here, or maybe have seperate "criteria" function
 *    criteria function could keep track of if it's been true, etc.
 * 4. (respond?) function. Executes the commands corresponding to each state
 * 5. Function for responding to ground comms?
 *
 * Different Loops:
 * 1: 50Hz Servos (keep state machine the same)?
 * 2. 500Hz update sensor measurements
 * 3. 100Hz Kalman filter (pre-flight)
 * 4. 250Hz pure-integration (during flight) - low passed?
 * 5. 50Hz data/telemetry (might put UWB in here as well)
 *
 * What will be done in each state:
 * 1. Pad_Idle:
 * - Kalman Filter (if the accel norm is > 10, switch to pure gyro)
 * - Communications with pad (can enable camera, etc.)
 * - If an SD is inserted (goes in slow loop), offload data
 * 2. Powered flight
 * - enable camera(if not already)
 * - Controller
 * - Integrate w/ gyro
 * - log all data
 * - transmit telemetry
 * 3. Coast
 * - Just check transition condition
 * - ntegrate w/ gyro
 * - log data
 * - transmit telemetru
 * 4. Ballistic Descent
 * - light parachute
 * - log data
 * - transmit telemtry
 * - integrate with gyro
 * 5. Parachute descent
 * - Do same as above, minus lighting parachute
 * - check transition
 * 6. Landed
 * - same as above
 * - disable camera
 * - log for ~1 minute more
 * - if SD inserted, offload
 *
 * Data to be transmitted:
 * 1. Mag,Accel,Gyro,Baro,UWB, UWB Status/errors
 * 2. Temperature (just pick the one honestly)
 * 3. Continuity
 * 4. Battery Voltage
 * 5. Pyro CMD Status
 * 6. Loop dt for each loop
 *
 * What does ground station need to be able to do?
 * - Command pyro ignition (needs redundancy)
 * - Command camera enable/disable
 * - Start/stop data log
 * Read:
 * - Orientation
 * - mag,accel,gyro,baro,UWB,UWB Status,continuity,battery voltage (errors?)
 * - loop time for each loop
 * - ^just use everything that would be logged to keep it simple
 *
 *
 * */

#ifndef STATE_MACHINE_H
#define STATE_MACHINE_H

#include "control_timer.h"
#include "controller.h"
#include "../Devices/Storage/LOG.h"
#include "../Interface/serial_read.h"
#include "../Devices/sx126x/sx126x_interface.h"
#include "../Nav/kalman.h"
#include "../Interface/board.h"

// --- Constants ---
#define THRESH_LIFTOFF_ACCEL    14.0f  // m/s^2
#define THRESH_BURNOUT_ACCEL    7.0f   // m/s^2
#define THRESH_LANDING_ALT      5.0f  // meters

#define BUZZER_ENABLED			0
#define PYRO_ENABLED			1

//If 0, use printf instead of LoRa
#define SEND_VIA_LORA			1
#define EN_LOG_TO_FLASH			1

//PID Defines
#define ROCKET_Kp				20.0f//-10.0f
#define ROCKET_Ki				15.0f
#define ROCKET_Kd				3.0f

//Max integral term to prevent windup
#define INTEGRAL_MAX			1.5f

// Buffer size: Make sure this is large enough for your longest line!
#define LOG_BUFFER_SIZE 512

#define MAX_LORA_TIMEOUT_uS		1000

//Rocket States of Flight
// --- Enums ---
typedef enum {
    STATE_PAD_IDLE = 0,
    STATE_POWERED_FLIGHT,
    STATE_COAST,           // "Check Burnout" leads here
    STATE_BALLISTIC_DESCENT,
    STATE_PARACHUTE_DESCENT,
    STATE_LANDED
} FlightState_t;

//For Sending/Recieving commands via LoRa
typedef enum {
	CMD_MEKF_TOGGLE = 12,
	CMD_LOG_TOGGLE 	= 67,
	CMD_FIRE_PYRO1	= 42,
	CMD_CAM_TOGGLE	= 69,
	CMD_DISABLE_SND = 73
} LoRaCMD_Enum;


//For sending data via LoRa
typedef struct __attribute__((packed)) {
    // --- Arrays (Vectors) ---
    float32_t q_est[4];
    float32_t gyro[3];
    float32_t accel[3];
    float32_t mag[3];

    // --- Control & Timing (Floats) ---
    float32_t PID_X_cmd;
    float32_t PID_Y_cmd;
    float32_t dt_250hz;
    float32_t dt_50hz;

    // --- State Data (Floats) ---
    float32_t height;
    float32_t mainBattV;
    float32_t UWB_dist;

    // --- Flags & Enums (uint8_t to save space) ---
    uint8_t state;
    uint8_t MEKF_enabled;
    uint8_t pyro_fired;
    uint8_t cont_PY1;     // Continuity
    uint8_t log_enabled;
    uint8_t cam_enabled;
    uint8_t snd_en;

    uint8_t pkt_cnt; //Count which packet it is
} LoRa_Data_PKT;

// --- Rocket State Struct (Singleton) ---
typedef struct {
    // Current State
    FlightState_t state;
    mavBoardTypedef MAV;

    //LoRa Communication:
    sx126x_hal_context_t sx126;

    //Loop Timers
    loopTimerTypeDef loop_50hz;
    loopTimerTypeDef loop_100hz;
    loopTimerTypeDef loop_250hz;

    asyncTimerTypeDef delay_70ms;
    asyncTimerTypeDef delay_15s;

    // Transition Timers
    transTimerTypeDef timer_liftoff;
    transTimerTypeDef timer_burnout;
    transTimerTypeDef timer_apogee;
    transTimerTypeDef timer_landing;

    //Buzzer Timer
    pulseTimerTypeDef pulse_1hz;
    pulseTimerTypeDef pulse_0p5hz;

    //PID Objects
    PID_TypeDef PID_X;
    PID_TypeDef PID_Y;
    float32_t q_err[4];
    float32_t v_des[3];

    //dt for controlling rocket:
    float32_t ctrl_dt;
    uint32_t dt_ctrl_startTime;

    //dt for sensor filtering
    uint32_t mekf_startTime;
    uint32_t gyro_int_startTime;
    float32_t mekf_dt;
	float32_t gyro_int_dt;

	//For storing Data
	bool log_enabled;
	char log_buffer[LOG_BUFFER_SIZE];
	bool log_initialized;
	bool log_offloaded;

	bool snd_en;
	LoRa_Data_PKT LORA_PKT;

    // Flags
    bool MEKF_enabled;


} RocketStateTypeDef;

// --- Global Instance ---
// Allows main.c and other files to access 'rocket.state' directly.
extern RocketStateTypeDef rocket;

// --- Functions ---
void state_machine_init();

//Initizlie timers for tracking loops. Wait to initialize this until right before the main loop to ensure proper timing
void state_machine_init_loops();
//Update the statemachine states and runs corresponding logic
void state_machine_update();
//Performs all the seperate timer loops, including sensor filtering and updating the state
void state_machine_call_loops();
//Log data to flash
void state_machine_log_data();
//Send Telemetry and Recieve Commands
void state_machine_telem();

void print_lora_packet(LoRa_Data_PKT* PKT);

#endif /* FLIGHT_FSM_H_ */



