/*
 * state_machine.c
 *
 *  Created on: Nov 27, 2025
 *      Author: gryet
 */

#include "state_machine.h"

// --- Global Instance Definition ---
RocketStateTypeDef rocket;

//For COM Port Communication (Serial String)

int log_cleared;

const char* LOG_HEADER		= "Q_W,Q_X,Q_Y,Q_Z,GYRO_X_FILT,GYRO_Y_FILT,GYRO_Z_FILT,ACCEL_X_FILT,ACCEL_Y_FILT,ACCEL_Z_FILT,MAG_X_FILT,MAG_Y_FILT,MAG_Z_FILT,BIAS_GYRO_X,BIAS_GYRO_Y,BIAS_GYRO_Z,BIAS_ACCEL_X,BIAS_ACCEL_Y,BIAS_ACCEL_Z,BIAS_MAG_X,BIAS_MAG_Y,BIAS_MAG_Z,CMD_X,CMD_Y,LOOP_250HZ_DT,LOOP_50HZ_DT,ALT_FILT (m),ROCKET STATE,MEKF_EN,PYRO_FIRED,CONT_PY1,BATT_V,UWB_DIST,LOG_EN,CAM_EN,Q_ERR_X,Q_ERR_Y,ALT_RAW,IMU_TEMP_C,PID_X_INT,PID_Y_INT,CLOCK_TIME,ERR_IMU,ERR_MAG,ERR_BARO,ERR_UWB\n";
const char* LOG_FLASH_FNAME	= "FlightData";
const char* LOG_SD_FNAME	= "FlightData.csv";

const char* CMD_MEKF_TOGGLE_STR	= "MEKF_TOGGLE";
const char* CMD_CAM_TOGGLE_STR	= "CAM_TOGGLE";
const char* CMD_FIRE_PYRO1_STR	= "FIRE_PYRO1";
const char* CMD_LOG_TOGGLE_STR	= "LOG_TOGGLE";

// --- 1. Initialization ---
void state_machine_init() {
    rocket.state = STATE_PAD_IDLE;

    //For Controlling the Rocket
    rocket.dt_ctrl_startTime = 0;
    rocket.ctrl_dt = 0.0f;
    //Sensor Filtering (2 Seperate timers because I'm paranoid)
    rocket.MEKF_enabled = true;
    rocket.mekf_startTime = 0;
	rocket.gyro_int_startTime = 0;
	rocket.mekf_dt = 0.0f;
	rocket.gyro_int_dt = 0.0f;

	rocket.v_des[0] = 0;
	rocket.v_des[1] = 0;
	rocket.v_des[2] = 1;

	rocket.log_enabled 		= false;
	rocket.log_initialized  = false;
	rocket.log_offloaded	= false;
	rocket.LORA_PKT.pkt_cnt = 0;
	rocket.snd_en			= true;
	log_cleared = 0;

	//Initialize LoRa Params:
	rocket.sx126.busyPin 	= RF_BUSY_Pin;
	rocket.sx126.busyPort 	= RF_BUSY_GPIO_Port;
	rocket.sx126.spiHandle 	= &hspi3;
	rocket.sx126.csPin 		= CS_RF_Pin;
	rocket.sx126.csPort 	= CS_RF_GPIO_Port;

    // Initialize Timers
    // 1. Pad -> Liftoff: Accel > 12 m/s^2 for 0.15s
    transTimer_init(&rocket.timer_liftoff, 150);
    // 2. Powered -> Coast: Net Accel < 2 m/s^2 for 0.5s
    transTimer_init(&rocket.timer_burnout, 500);
    // 3. Coast -> Ballistic: Descending for 0.5s
    transTimer_init(&rocket.timer_apogee, 500);
    // 4. Parachute -> Landed: Altitude < 10m for 5.0s
    transTimer_init(&rocket.timer_landing, 2000);

    //Initialize Buzzer Timers
    initPulse(&rocket.pulse_1hz, 1000);
    initPulse(&rocket.pulse_0p5hz, 500);

    //Initialize PID Objects
    PID_Init(&rocket.PID_X, ROCKET_Kp, ROCKET_Ki, ROCKET_Kd, INTEGRAL_MAX);
    PID_Init(&rocket.PID_Y, ROCKET_Kp, ROCKET_Ki, ROCKET_Kd, INTEGRAL_MAX);

    //Initialize Important Peripherals
    boardInit(&rocket.MAV);
    kalman_init(0.5, 0.05, 0.005, 0.1, 0.05, 0.5, 0.001, 0.05, 0.05);
    TVC_INIT();
    sx126x_init(&rocket.sx126);
}

void state_machine_init_loops() {
	loopTimer_init(&rocket.loop_50hz, 	50);
	loopTimer_init(&rocket.loop_100hz, 100);
	loopTimer_init(&rocket.loop_250hz, 250);

	asyncTimer_init(&rocket.delay_70ms, 100);
}

static void transfer_data_if_sd() {
	//If SD is Inserted while idle, offload data
	if (!rocket.log_offloaded && rocket.MAV.sd_inserted) {
		//If never initialized, there is no need to close the log
		if (rocket.log_initialized) {
			LOG_CLOSE();
		} else {
			LOG_INIT();
			HAL_Delay(100);
			if (stmlfs_mount(false) < 0) {
				LED_Set(LED_RED, SET);
			}
		}

		if (rocket.log_enabled) rocket.log_enabled = false;

		HAL_Delay(10);
		//Once closed, offload data
		LOG_TRANSFER_SD(LOG_FLASH_FNAME, LOG_SD_FNAME);
		HAL_Delay(100);
		//Clear Flash afterwards
		LOG_REMOVE(LOG_FLASH_FNAME);
		LOG_END();

		rocket.log_offloaded = true;
		//Signify finished
		LED_Set(LED_YELLOW, SET);
	}
}

// --- 2. Main State Machine Loop ---
void state_machine_update() {
    // State Logic
    switch (rocket.state) {

        case STATE_PAD_IDLE:
            if (transTimer_update(&rocket.timer_liftoff, (g_nav_t.accel[2] > THRESH_LIFTOFF_ACCEL))) {
                rocket.state = STATE_POWERED_FLIGHT;
            }
            LED_Set(LED_GREEN, SET);

            //If SD is Inserted while idle, offload data
            transfer_data_if_sd();

            break;

        case STATE_POWERED_FLIGHT:
        	//Calculating net accel (NO LONGER USING - only z should be needed):
//        	float32_t net_accel = vector_norm(g_nav_t.accel, 3);
            if (transTimer_update(&rocket.timer_burnout, (g_nav_t.accel[2] < THRESH_BURNOUT_ACCEL))) {
                rocket.state = STATE_COAST;
            }
            LED_Set(LED_YELLOW, SET);
            break;

        case STATE_COAST:
            // Check if descending (with noise buffer)
            bool is_descending = g_nav_t.height < (g_nav_t.max_height - 0.5);

            if (transTimer_update(&rocket.timer_apogee, is_descending)) {
                rocket.state = STATE_BALLISTIC_DESCENT;
            }
            LED_Set(LED_GREEN, RESET);
            LED_Set(LED_YELLOW, RESET);
            LED_Set(LED_RED, SET);
            break;

        case STATE_BALLISTIC_DESCENT:
#if PYRO_ENABLED
        	firePyro(&rocket.MAV, 1);
#endif
        	LED_Set(LED_YELLOW, SET);
            rocket.state = STATE_PARACHUTE_DESCENT;
            break;

        case STATE_PARACHUTE_DESCENT:
            if (transTimer_update(&rocket.timer_landing, (g_nav_t.height < THRESH_LANDING_ALT))) {
                rocket.state = STATE_LANDED;
            }
            LED_Set(LED_RED, RESET);
            //Initialzie timer for disabling log, camera, and re-enabling RF comms
            asyncTimer_init(&rocket.delay_15s, 15000);

            break;
        case STATE_LANDED:
        	LED_Set(LED_YELLOW, RESET);
        	LED_Set(LED_GREEN, SET);
        	//Want to be able to hear this jon
        	buzzerPulse(2000, &rocket.pulse_1hz);

        	//Disable log once threshold time has passed (5s -> transTimer
        	if(rocket.log_enabled == true && asyncTimer_checkStatus(&rocket.delay_15s)) {
        		//Close log in case of power cycle
        		rocket.log_enabled = false;
        		LOG_CLOSE();
        		stmlfs_unmount();
        		rocket.log_initialized = false;

        		//Disable recording
        		cameraDisable(&rocket.MAV);
        		//Re-enable recieving RF Cmds
        		rocket.snd_en = true;
        	}

        	//Offload data:
        	//If SD is Inserted while idle, offload data
        	transfer_data_if_sd();

            break;
    }
}


void state_machine_call_loops() {
	loopTimer_update(&rocket.loop_50hz);
	loopTimer_update(&rocket.loop_100hz);
	loopTimer_update(&rocket.loop_250hz);

	if(asyncTimer_checkStatus(&rocket.delay_70ms)) {
		//Call telemetry function @14Hz
		state_machine_telem();
		//Reset the async delay
		asyncTimer_set(&rocket.delay_70ms);
	}

	//50Hz loop
	if (rocket.loop_50hz.status) {
		//Update Rocket State
		state_machine_update();
		//Update Low Frequency Sensors
		kalman_update_h_w_EMA();
		kalman_update_UWB();
		//Update Temperature reading
		ICM_UPDATE_TEMP(&g_nav_t.IMU);

		if(rocket.state == STATE_POWERED_FLIGHT) {
			if(rocket.dt_ctrl_startTime == 0) {
				rocket.dt_ctrl_startTime = HAL_GetTick();
			}

			//Calculate Q error Term
			get_q_err(rocket.v_des, g_nav_t.q_est, rocket.q_err);

			rocket.ctrl_dt = (float32_t) (HAL_GetTick() - rocket.dt_ctrl_startTime) / 1000.0f;
			rocket.dt_ctrl_startTime = HAL_GetTick();
			//Calculate PID Result (error is negative b/c negative feedback)s
			PID_Update(&rocket.PID_X, - rocket.q_err[1], g_nav_t.gyro[0], rocket.ctrl_dt);
			PID_Update(&rocket.PID_Y, - rocket.q_err[2], g_nav_t.gyro[1], rocket.ctrl_dt);

			//Command TVC Mount (y is inverted because servo is backwards)
			TVC_CMD(rocket.PID_X.cmd_out, - rocket.PID_Y.cmd_out);
		}
		//Update board status based on battery
		boardUpdate(&rocket.MAV);
		//Handling logging and telemetry
		state_machine_log_data();

		if(rocket.state != STATE_PAD_IDLE) {
			rocket.MEKF_enabled = false;
		}

#if BUZZER_ENABLED
		if((rocket.state == STATE_PAD_IDLE) || (rocket.state == STATE_LANDED)) {
			buzzerPulse(2000, &rocket.pulse_1hz);
		} else {
			buzzerPulse(2000, &rocket.pulse_0p5hz);
		}
#endif

	}

	//100Hz loop
	if (rocket.MEKF_enabled && rocket.loop_100hz.status) {
		if(rocket.mekf_startTime == 0) {
			rocket.mekf_startTime = HAL_GetTick();
		}

		//Update delta t since last sensor measurement
		rocket.mekf_dt = (float32_t) (HAL_GetTick() - rocket.mekf_startTime) / 1000.0f;
		rocket.mekf_startTime = HAL_GetTick();

		kalman_update_w_MEKF(rocket.mekf_dt);
	}

	//250Hz loop
	if (rocket.loop_250hz.status) {
		if(!rocket.MEKF_enabled) {
			if(rocket.gyro_int_startTime == 0) {
				rocket.gyro_int_startTime = HAL_GetTick();
			}

			//Update delta t since last sensor measurement
			rocket.gyro_int_dt = (float32_t) (HAL_GetTick() - rocket.gyro_int_startTime) / 1000.0f;
			rocket.gyro_int_startTime = HAL_GetTick();

			kalman_update_w_gyro(rocket.gyro_int_dt);
		}
		kalman_update_sensors();
	}

}

// Helper function: Converts floats to text and appends to buffer
// Returns: Number of CHARACTERS written (not number of elements)
static int append_float_array(int offset, float32_t* arr, int len) {
    int original_offset = offset;

    for(int i = 0; i < len; i++) {
        // Safe check to ensure we don't overflow the buffer
        if (offset >= LOG_BUFFER_SIZE) break;

        // Print the float into the buffer at the current offset
        // Returns number of characters written (e.g., "0.123," is 6 chars)
        int written = snprintf(rocket.log_buffer + offset, LOG_BUFFER_SIZE - offset, "%.3f,", arr[i]);

        // Advance the offset by the number of characters written
        if (written > 0) {
            offset += written;
        }
    }

    // Return total characters added so the main function keeps track
    return offset - original_offset;
}

void state_machine_log_data() {
	//If logging to flash is enabled, append additional data to buffer to log to flash
	//We log more here because we can write faster (not limited by RF throughput)
#if EN_LOG_TO_FLASH
	if (rocket.log_enabled) {

		if(!rocket.log_initialized) {
			LOG_INIT();
			HAL_Delay(100);
			LOG_CLEAR();
			//log_cleared = 1;
			//Prepare log file
			LOG_START(LOG_FLASH_FNAME);
			HAL_Delay(100);
			//Write Header
			LOG_DATA(LOG_HEADER);
			rocket.log_initialized = true;
		}

		//storing buffer offset
		int offset = 0;

		float clock_time = (float) HAL_GetTick() / 1000;

		// --- 1. APPEND ARRAYS ---
		// We pass (buffer + offset) to write at the end of the current string
		// We subtract offset from size to prevent overflow
		offset += append_float_array(offset, g_nav_t.q_est, 4);
		offset += append_float_array(offset, g_nav_t.gyro, 3);
		offset += append_float_array(offset, g_nav_t.accel, 3);
		offset += append_float_array(offset, g_nav_t.mag, 3);

		//Add biases: not part of telemetry to save bandwidth
		offset += append_float_array(offset, g_nav_t.bias_gyro, 3);
		offset += append_float_array(offset, g_nav_t.bias_accel, 3);
		offset += append_float_array(offset, g_nav_t.bias_mag, 3);

		//Append Next elements
		// Note: Added \n at the end for line termination
		int written = snprintf(rocket.log_buffer + offset, LOG_BUFFER_SIZE - offset,
					 "%.3f,%.3f,%.3f,%.3f,%.3f,%d,%d,%d,%d,%.3f,%.3f,%d,%d",
					 rocket.PID_X.cmd_out,rocket.PID_Y.cmd_out,  // PID
					 rocket.loop_250hz.dt, rocket.loop_50hz.dt,  // Timing
					 g_nav_t.height,							 // Height
					 rocket.state,               				 // State
					 rocket.MEKF_enabled, rocket.MAV.pyro_fired, // Flags
					 rocket.MAV.cont_PY1, rocket.MAV.mainBattV,  // Hardware
					 g_nav_t.UWB_distance,                       // UWB
					 rocket.log_enabled,						 //for reading log
					 rocket.MAV.cam_enabled
					);

		if (written > 0) offset += written;

		written = snprintf(rocket.log_buffer + offset, LOG_BUFFER_SIZE - offset,
						 ",%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%d,%d,%d,%ld\n",
						 rocket.q_err[1],
						 rocket.q_err[2],
						 g_nav_t.BARO.height,
						 g_nav_t.IMU.temp,
						 rocket.PID_X.integral_sum,
						 rocket.PID_Y.integral_sum,
						 clock_time,
						 g_nav_t.IMU.errors,
						 g_nav_t.MAG.errors,
						 g_nav_t.BARO.errors,
						 g_nav_t.UWB_errors
						);

		if (written > 0) offset += written;

		LOG_DATA(rocket.log_buffer);
	}
#endif

}

void state_machine_telem() {
	// Write Data to LoRa Packet:

	// 1. Copy Arrays (Vectors)
	memcpy(rocket.LORA_PKT.q_est,   g_nav_t.q_est,  sizeof(g_nav_t.q_est));
	memcpy(rocket.LORA_PKT.gyro,    g_nav_t.gyro,   sizeof(g_nav_t.gyro));
	memcpy(rocket.LORA_PKT.accel,   g_nav_t.accel,  sizeof(g_nav_t.accel));
	memcpy(rocket.LORA_PKT.mag,     g_nav_t.mag,    sizeof(g_nav_t.mag));

	// 2. Copy Control & Timing
	rocket.LORA_PKT.PID_X_cmd   = rocket.PID_X.cmd_out;
	rocket.LORA_PKT.PID_Y_cmd   = rocket.PID_Y.cmd_out;
	rocket.LORA_PKT.dt_250hz    = rocket.loop_250hz.dt;
	rocket.LORA_PKT.dt_50hz     = rocket.loop_50hz.dt;

	// 3. Copy State Data
	rocket.LORA_PKT.height      = g_nav_t.height;
	rocket.LORA_PKT.mainBattV   = rocket.MAV.mainBattV;
	rocket.LORA_PKT.UWB_dist    = g_nav_t.UWB_distance;

	// 4. Copy Flags (Cast to uint8_t to enforce size)
	rocket.LORA_PKT.state        = (uint8_t) rocket.state;
	rocket.LORA_PKT.MEKF_enabled = (uint8_t) rocket.MEKF_enabled;
	rocket.LORA_PKT.pyro_fired   = (uint8_t) rocket.MAV.pyro_fired;
	rocket.LORA_PKT.cont_PY1     = (uint8_t) rocket.MAV.cont_PY1;
	rocket.LORA_PKT.log_enabled  = (uint8_t) rocket.log_enabled;
	rocket.LORA_PKT.cam_enabled  = (uint8_t) rocket.MAV.cam_enabled;
	rocket.LORA_PKT.snd_en		 = (uint8_t) rocket.snd_en;

#if SEND_VIA_LORA

	//Only transmit/recieve if not busy
	if(!rocket.MAV.rf_busy) {
		//Recieve logic:
		if(rocket.LORA_PKT.pkt_cnt < 10) {
			if (rocket.snd_en) {
				rocket.LORA_PKT.pkt_cnt++;
			} else {
				rocket.LORA_PKT.pkt_cnt = 1;
			}

			sx126x_Tx(&rocket.sx126, (uint8_t*) &rocket.LORA_PKT, sizeof(LoRa_Data_PKT), MAX_LORA_TIMEOUT_uS);
		} else {
			uint8_t rx_cmd_buff[32] = { 0 };
			uint8_t msgLen;
			uint8_t rxStatus;

			//Now, Check to see if ground station computer sent any messages
			rxStatus = sx126x_Rx(&rocket.sx126, rx_cmd_buff, &msgLen, 100);
			if (!rxStatus) {
				rocket.LORA_PKT.pkt_cnt = 0;

				uint8_t received_cmd = rx_cmd_buff[0]; // Direct read
				//printf("CMD Received: %d\n", received_cmd);
				switch (received_cmd) {
					case CMD_MEKF_TOGGLE:
						rocket.MEKF_enabled = !rocket.MEKF_enabled;
						//printf("MEKF Toggled: %d\n", rocket.MEKF_enabled);
						break;

					case CMD_LOG_TOGGLE:
						rocket.log_enabled = !rocket.log_enabled;
						//printf("Logging Toggled: %d\n", rocket.log_enabled);
						break;

					case CMD_FIRE_PYRO1:
						//printf("!!! FIRING PYRO 1 !!!\n");
						firePyro(&rocket.MAV, 1);
						break;

					case CMD_CAM_TOGGLE:
						if(rocket.MAV.cam_enabled) {
							cameraDisable(&rocket.MAV);
							//printf("Cam: DISABLED\n");
						} else {
							cameraEnable(&rocket.MAV);
							//printf("Cam: ENABLED\n");
						}
						break;
					case CMD_DISABLE_SND:
						rocket.snd_en = false;
						break;
					default:
						//printf("Unknown Command: %d\n", received_cmd);
						break;
				}

			} else {
				rocket.LORA_PKT.pkt_cnt = 9;
			}
		}

	}
#else
	//If not logging via LoRa, log via USB
	print_lora_packet(&rocket.LORA_PKT);
	if (rocket.state == STATE_PAD_IDLE) {

		if(UserBuffer[0] != '\0') {
			if(commsRecieveCmp(CMD_MEKF_TOGGLE_STR)) {
				//printf("MEKF CMD RECIEVED\n");
				//Toggle whether the MEKF is enabled
				rocket.MEKF_enabled = !rocket.MEKF_enabled;
			} else if (commsRecieveCmp(CMD_LOG_TOGGLE_STR)) {
				//printf("LOG CMD RECIEVED\n");
				//Toggle whether logging is enabled
				rocket.log_enabled = !rocket.log_enabled;
			} else if (commsRecieveCmp(CMD_FIRE_PYRO1_STR)) {
				//printf("PYRO CMD RECIEVED\n");
				//Fire Pyro 1
				firePyro(&rocket.MAV, 1);
			} else if (commsRecieveCmp(CMD_CAM_TOGGLE_STR)) {
				//printf("CAM CMD RECIEVED\n");
				//Switch Camera State
				if(rocket.MAV.cam_enabled) {
					cameraDisable(&rocket.MAV);
				} else {
					cameraEnable(&rocket.MAV);
				}
			}
			memset(UserBuffer, '\0', 32);
		}
	}
#endif
}


void print_lora_packet(LoRa_Data_PKT* PKT) {
	// Pure CSV format matching the LoRa header structure
	printf("%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.4f,%.4f,%.2f,%.2f,%.3f,%d,%d,%d,%d,%d,%d,%d\n",
		PKT->q_est[0], PKT->q_est[1], PKT->q_est[2], PKT->q_est[3],
		PKT->gyro[0], PKT->gyro[1], PKT->gyro[2],
		PKT->accel[0], PKT->accel[1], PKT->accel[2],
		PKT->mag[0], PKT->mag[1], PKT->mag[2],
		PKT->PID_X_cmd, PKT->PID_Y_cmd,
		PKT->dt_250hz, PKT->dt_50hz,
		PKT->height, PKT->mainBattV, PKT->UWB_dist,
		PKT->state, PKT->MEKF_enabled, PKT->pyro_fired,
		PKT->cont_PY1, PKT->log_enabled, PKT->cam_enabled, PKT->snd_en
	);
}

