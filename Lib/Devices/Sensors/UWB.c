#include "UWB.h"

//Static Defines

static uint8_t rx_buffer[RX_BUF_LEN];

/* Frames used in the ranging process*/
static uint8_t tx_poll_msg[] = { 0x41, 0x88, 0, 0xCA, 0xDE, 'W', 'A', 'V', 'E', 0x21 };
static uint8_t rx_resp_msg[] = { 0x41, 0x88, 0, 0xCA, 0xDE, 'V', 'E', 'W', 'A', 0x10, 0x02, 0, 0 };
static uint8_t tx_final_msg[] = { 0x41, 0x88, 0, 0xCA, 0xDE, 'W', 'A', 'V', 'E', 0x23, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };

static uint8_t rx_poll_msg[] = { 0x41, 0x88, 0, 0xCA, 0xDE, 'W', 'A', 'V', 'E', 0x21, 0, 0 };
static uint8_t tx_resp_msg[] = { 0x41, 0x88, 0, 0xCA, 0xDE, 'V', 'E', 'W', 'A', 0x10, 0x02, 0, 0, 0, 0 };
static uint8_t rx_final_msg[] = { 0x41, 0x88, 0, 0xCA, 0xDE, 'W', 'A', 'V', 'E', 0x23, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };

/* Frame sequence number, incremented after each transmission. */
static uint8_t frame_seq_nb = 0;
/* Hold copy of status register state here for reference so that it can be examined at a debug breakpoint. */
static uint32_t status_reg = 0;

/* Time-stamps of frames transmission/reception, expressed in device time units. */
static uint64_t poll_tx_ts;
static uint64_t resp_rx_ts;
static uint64_t final_tx_ts;

/* Timestamps of frames transmission/reception. */
static uint64_t poll_rx_ts;
static uint64_t resp_tx_ts;
static uint64_t final_rx_ts;

static dwt_config_t config = {
      5,                /* Channel number. */
      DWT_PLEN_128,     /* Preamble length. Used in TX only. */
      DWT_PAC8,         /* Preamble acquisition chunk size. Used in RX only. */
      9,                /* TX preamble code. Used in TX only. */
      9,                /* RX preamble code. Used in RX only. */
      1,                /* 0 to use standard 8 symbol SFD, 1 to use non-standard 8 symbol, 2 for non-standard 16 symbol SFD and 3 for 4z 8 symbol SDF type */
	  DWT_BR_6M8,       /* Data rate. */
      DWT_PHRMODE_STD,  /* PHY header mode. */
      DWT_PHRRATE_STD,  /* PHY header rate. */
      (129 + 8 - 8),    /* SFD timeout (preamble length + 1 + SFD length - PAC size). Used in RX only. */
      DWT_STS_MODE_OFF, /* STS disabled */
      DWT_STS_LEN_64,   /* STS length see allowed values in Enum dwt_sts_lengths_e */
      DWT_PDOA_M0       /* PDOA mode off */
};


//Functions

HAL_StatusTypeDef UWB_INIT(UWB_ModeTypeDef UWB_MODE) {
	//printf("Probing\n");
	//Probe Device for correct device driver
	dwt_probe((struct dwt_probe_s *)&dw3000_probe_interf);

	if (dwt_initialise(DWT_DW_INIT) == DWT_ERROR) {
		if (UWB_DEBUG) {
			printf("UWB INIT FAILED\n");
		}

		return HAL_ERROR;
	}

	//printf("Resetting\n");
	dwt_softreset(0);

	HAL_Delay(200);


//	ull_softreset
	// Configure DW IC.
	/* if the dwt_configure returns DWT_ERROR either the PLL or RX calibration has failed the host should reset the device */
	if (dwt_configure(&config))
	{
		if (UWB_DEBUG) {
			printf("UWB CONFIG FAILED\n");
		}
		return HAL_ERROR;
	}

	/* Configure the TX spectrum parameters (power, PG delay and PG count) */
	dwt_configuretxrf(&txconfig_options);

	/* Apply default antenna delay value. See NOTE 1 below. */
	dwt_setrxantennadelay(RX_ANT_DLY);
	dwt_settxantennadelay(TX_ANT_DLY);

	/* Set expected response's delay and timeout. See NOTE 4, 5 and 7 below.
	 * As this example only handles one incoming frame with always the same delay and timeout, those values can be set here once for all. */

	if (UWB_MODE == DS_TWR_INITIATOR) {
		dwt_setrxaftertxdelay(POLL_TX_TO_RESP_RX_DLY_UUS);
		dwt_setrxtimeout(RESP_RX_TIMEOUT_UUS);
		dwt_setpreambledetecttimeout(PRE_TIMEOUT);
	}



	//printf("UWB Successfully Initialized\n");
	return HAL_OK;
}

HAL_StatusTypeDef UWB_DS_TWR_INITIATE() {
	HAL_StatusTypeDef UWB_STATUS = HAL_ERROR;

	tx_poll_msg[ALL_MSG_SN_IDX] = frame_seq_nb;
	dwt_writetxdata(sizeof(tx_poll_msg), tx_poll_msg, 0);  /* Zero offset in TX buffer. */
	dwt_writetxfctrl(sizeof(tx_poll_msg) + FCS_LEN, 0, 1); /* Zero offset in TX buffer, ranging. */

	/* Start transmission, indicating that a response is expected so that reception is enabled automatically after the frame is sent and the delay
	 * set by dwt_setrxaftertxdelay() has elapsed. */
	dwt_starttx(DWT_START_TX_IMMEDIATE | DWT_RESPONSE_EXPECTED);

	/* We assume that the transmission is achieved correctly, poll for reception of a frame or error/timeout. See NOTE 10 below. */
	waitforsysstatus(&status_reg, NULL, (DWT_INT_RXFCG_BIT_MASK | SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR), 0);

	/* Increment frame sequence number after transmission of the poll message (modulo 256). */
	frame_seq_nb++;

	if (status_reg & DWT_INT_RXFCG_BIT_MASK)
	{
		uint16_t frame_len;

		/* Clear good RX frame event and TX frame sent in the DW IC status register. */
		dwt_writesysstatuslo(DWT_INT_RXFCG_BIT_MASK | DWT_INT_TXFRS_BIT_MASK);

		/* A frame has been received, read it into the local buffer. */
		frame_len = dwt_getframelength(0);
		if (frame_len <= RX_BUF_LEN)
		{
			dwt_readrxdata(rx_buffer, frame_len, 0);
		}

		/* Check that the frame is the expected response from the companion "DS TWR responder" example.
		 * As the sequence number field of the frame is not relevant, it is cleared to simplify the validation of the frame. */
		rx_buffer[ALL_MSG_SN_IDX] = 0;
		if (memcmp(rx_buffer, rx_resp_msg, ALL_MSG_COMMON_LEN) == 0)
		{
			uint32_t final_tx_time;
			int ret;

			/* Retrieve poll transmission and response reception timestamp. */
			poll_tx_ts = get_tx_timestamp_u64();
			resp_rx_ts = get_rx_timestamp_u64();

			/* Compute final message transmission time. See NOTE 11 below. */
			final_tx_time = (resp_rx_ts + (RESP_RX_TO_FINAL_TX_DLY_UUS * UUS_TO_DWT_TIME)) >> 8;
			dwt_setdelayedtrxtime(final_tx_time);

			/* Final TX timestamp is the transmission time we programmed plus the TX antenna delay. */
			final_tx_ts = (((uint64_t)(final_tx_time & 0xFFFFFFFEUL)) << 8) + TX_ANT_DLY;

			/* Write all timestamps in the final message. See NOTE 12 below. */
			final_msg_set_ts(&tx_final_msg[FINAL_MSG_POLL_TX_TS_IDX], poll_tx_ts);
			final_msg_set_ts(&tx_final_msg[FINAL_MSG_RESP_RX_TS_IDX], resp_rx_ts);
			final_msg_set_ts(&tx_final_msg[FINAL_MSG_FINAL_TX_TS_IDX], final_tx_ts);

			/* Write and send final message. See NOTE 9 below. */
			tx_final_msg[ALL_MSG_SN_IDX] = frame_seq_nb;
			dwt_writetxdata(sizeof(tx_final_msg), tx_final_msg, 0); /* Zero offset in TX buffer. */
			dwt_writetxfctrl(sizeof(tx_final_msg) + FCS_LEN, 0, 1); /* Zero offset in TX buffer, ranging bit set. */

			ret = dwt_starttx(DWT_START_TX_DELAYED);
			/* If dwt_starttx() returns an error, abandon this ranging exchange and proceed to the next one. See NOTE 13 below. */
			if (ret == DWT_SUCCESS)
			{
				/* Poll DW IC until TX frame sent event set. See NOTE 10 below. */
				waitforsysstatus(NULL, NULL, DWT_INT_TXFRS_BIT_MASK, 0);

				/* Clear TXFRS event. */
				dwt_writesysstatuslo(DWT_INT_TXFRS_BIT_MASK);

				/* Increment frame sequence number after transmission of the final message (modulo 256). */
				frame_seq_nb++;

				UWB_STATUS = HAL_OK;
			}
		}
	}
	else
	{
		/* Clear RX error/timeout events in the DW IC status register. */
		dwt_writesysstatuslo(SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR | DWT_INT_TXFRS_BIT_MASK);
	}

	return UWB_STATUS;
}

HAL_StatusTypeDef UWB_DS_TWR_RESPOND(float *distance) {
	HAL_StatusTypeDef UWB_STATE = HAL_ERROR;

	dwt_setpreambledetecttimeout(0);
	/* Clear reception timeout to start next ranging process. */
	dwt_setrxtimeout(UWB_RESP_TIMEOUT_MAX);

	/* Activate reception immediately. */
	dwt_rxenable(DWT_START_RX_IMMEDIATE);

	/* Poll for reception of a frame or error/timeout. See NOTE 8 below. */
	waitforsysstatus(&status_reg, NULL, (DWT_INT_RXFCG_BIT_MASK | SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR), 0);

	if (status_reg & DWT_INT_RXFCG_BIT_MASK)
	{
	  uint16_t frame_len;

	  /* Clear good RX frame event in the DW IC status register. */
	  dwt_writesysstatuslo(DWT_INT_RXFCG_BIT_MASK);

	  /* A frame has been received, read it into the local buffer. */
	  frame_len = dwt_getframelength(0);
	  if (frame_len <= RX_BUF_LEN)
	  {
		  dwt_readrxdata(rx_buffer, frame_len, 0);
	  }

	  /* Check that the frame is a poll sent by "DS TWR initiator" example.
	   * As the sequence number field of the frame is not relevant, it is cleared to simplify the validation of the frame. */
	  rx_buffer[ALL_MSG_SN_IDX] = 0;
	  if (memcmp(rx_buffer, rx_poll_msg, ALL_MSG_COMMON_LEN) == 0)
	  {
		  uint32_t resp_tx_time;
		  int ret;

		  /* Retrieve poll reception timestamp. */
		  poll_rx_ts = get_rx_timestamp_u64();

		  /* Set send time for response. See NOTE 9 below. */
		  resp_tx_time = (poll_rx_ts + (POLL_RX_TO_RESP_TX_DLY_UUS * UUS_TO_DWT_TIME)) >> 8;
		  dwt_setdelayedtrxtime(resp_tx_time);

		  /* Set expected delay and timeout for final message reception. See NOTE 4 and 5 below. */
		  dwt_setrxaftertxdelay(RESP_TX_TO_FINAL_RX_DLY_UUS);
		  dwt_setrxtimeout(FINAL_RX_TIMEOUT_UUS);
		  /* Set preamble timeout for expected frames. See NOTE 6 below. */
		  dwt_setpreambledetecttimeout(PRE_TIMEOUT);

		  /* Write and send the response message. See NOTE 10 below.*/
		  tx_resp_msg[ALL_MSG_SN_IDX] = frame_seq_nb;
		  dwt_writetxdata(sizeof(tx_resp_msg), tx_resp_msg, 0); /* Zero offset in TX buffer. */
		  dwt_writetxfctrl(sizeof(tx_resp_msg), 0, 1);          /* Zero offset in TX buffer, ranging. */
		  ret = dwt_starttx(DWT_START_TX_DELAYED | DWT_RESPONSE_EXPECTED);

		  /* If dwt_starttx() returns an error, abandon this ranging exchange and proceed to the next one. See NOTE 11 below. */
		  if (ret == DWT_ERROR)
		  {
			  return UWB_STATE;
		  }

		  /* Poll for reception of expected "final" frame or error/timeout. See NOTE 8 below. */
		  waitforsysstatus(&status_reg, NULL, (DWT_INT_RXFCG_BIT_MASK | SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR), 0);

		  /* Increment frame sequence number after transmission of the response message (modulo 256). */
		  frame_seq_nb++;

		  if (status_reg & DWT_INT_RXFCG_BIT_MASK)
		  {
			  /* Clear good RX frame event and TX frame sent in the DW IC status register. */
			  dwt_writesysstatuslo(DWT_INT_RXFCG_BIT_MASK | DWT_INT_TXFRS_BIT_MASK);

			  /* A frame has been received, read it into the local buffer. */
			  frame_len = dwt_getframelength(0);
			  if (frame_len <= RX_BUF_LEN)
			  {
				  dwt_readrxdata(rx_buffer, frame_len, 0);
			  }

			  /* Check that the frame is a final message sent by "DS TWR initiator" example.
			   * As the sequence number field of the frame is not used in this example, it can be zeroed to ease the validation of the frame. */
			  rx_buffer[ALL_MSG_SN_IDX] = 0;
			  if (memcmp(rx_buffer, rx_final_msg, ALL_MSG_COMMON_LEN) == 0)
			  {
				  uint32_t poll_tx_ts, resp_rx_ts, final_tx_ts;
				  uint32_t poll_rx_ts_32, resp_tx_ts_32, final_rx_ts_32;
				  double Ra, Rb, Da, Db;
				  int64_t tof_dtu;

				  /* Retrieve response transmission and final reception timestamps. */
				  resp_tx_ts = get_tx_timestamp_u64();
				  final_rx_ts = get_rx_timestamp_u64();

				  /* Get timestamps embedded in the final message. */
				  final_msg_get_ts(&rx_buffer[FINAL_MSG_POLL_TX_TS_IDX], &poll_tx_ts);
				  final_msg_get_ts(&rx_buffer[FINAL_MSG_RESP_RX_TS_IDX], &resp_rx_ts);
				  final_msg_get_ts(&rx_buffer[FINAL_MSG_FINAL_TX_TS_IDX], &final_tx_ts);

				  /* Compute time of flight. 32-bit subtractions give correct answers even if clock has wrapped. See NOTE 12 below. */
				  poll_rx_ts_32 = (uint32_t)poll_rx_ts;
				  resp_tx_ts_32 = (uint32_t)resp_tx_ts;
				  final_rx_ts_32 = (uint32_t)final_rx_ts;
				  Ra = (double)(resp_rx_ts - poll_tx_ts);
				  Rb = (double)(final_rx_ts_32 - resp_tx_ts_32);
				  Da = (double)(final_tx_ts - resp_rx_ts);
				  Db = (double)(resp_tx_ts_32 - poll_rx_ts_32);
				  tof_dtu = (int64_t)((Ra * Rb - Da * Db) / (Ra + Rb + Da + Db));

				  float tof = tof_dtu * DWT_TIME_UNITS;
				  *distance = tof * SPEED_OF_LIGHT;

				  UWB_STATE = HAL_OK;

				  if (UWB_DEBUG) {
					  char dist_str[16] = { 0 };
					  /* Display computed distance on LCD. */
					  sprintf(dist_str, "DIST: %3.2f m", *distance);
					  printf(dist_str);
				  }
			  }
		  }
		  else
		  {
			  /* Clear RX error/timeout events in the DW IC status register. */
			  dwt_writesysstatuslo(SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
		  }
	  }
	}
	else
	{
	  /* Clear RX error/timeout events in the DW IC status register. */
	  dwt_writesysstatuslo(SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
	}

	return UWB_STATE;
}


//Helpers

uint64_t get_tx_timestamp_u64(void)
{
    uint8_t ts_tab[5];
    uint64_t ts = 0;
    int8_t i;
    dwt_readtxtimestamp(ts_tab);
    for (i = 4; i >= 0; i--)
    {
        ts <<= 8;
        ts |= ts_tab[i];
    }
    return ts;
}

uint64_t get_rx_timestamp_u64(void)
{
    uint8_t ts_tab[5];
    uint64_t ts = 0;
    int8_t i;
    dwt_readrxtimestamp(ts_tab, 0);
    for (i = 4; i >= 0; i--)
    {
        ts <<= 8;
        ts |= ts_tab[i];
    }
    return ts;
}

void final_msg_get_ts(const uint8_t *ts_field, uint32_t *ts)
{
    uint8_t i;
    *ts = 0;
    for (i = 0; i < FINAL_MSG_TS_LEN; i++)
    {
        *ts += ((uint32_t)ts_field[i] << (i * 8));
    }
}

void final_msg_set_ts(uint8_t *ts_field, uint64_t ts)
{
    uint8_t i;
    for (i = 0; i < FINAL_MSG_TS_LEN; i++)
    {
        ts_field[i] = (uint8_t)ts;
        ts >>= 8;
    }
}

void waitforsysstatus(uint32_t *lo_result, uint32_t *hi_result, uint32_t lo_mask, uint32_t hi_mask) {
	if (UWB_DEBUG) {
		printf("Waiting for UWB Status...\n");
	}

	uint32_t lo_result_tmp = 0;
	uint32_t hi_result_tmp = 0;

	// If a mask has been passed into the function for the system status register (lower 32-bits)
	if (lo_mask)
	{
		//printf("Low mask");
		while (!((lo_result_tmp = dwt_readsysstatuslo()) & (lo_mask)))
		{
			// If a mask value is set for the system status register (higher 32-bits)
			if (hi_mask)
			{
				// If mask value for the system status register (higher 32-bits) is found
				if ((hi_result_tmp = dwt_readsysstatushi()) & hi_mask)
				{
					break;
				}
			}
		}
	}
	// if only a mask value for the system status register (higher 32-bits) is set
	else if (hi_mask)
	{
		//printf("High mask");
		while (!((hi_result_tmp = dwt_readsysstatushi()) & (hi_mask))) { };
	}

	if (lo_result != NULL)
	{
		*lo_result = lo_result_tmp;
	}

	if (hi_result != NULL)
	{
		*hi_result = hi_result_tmp;
	}

}
