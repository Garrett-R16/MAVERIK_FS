#include "sx126x_interface.h"

//LoRa config (at least for now) - can take more of a look into down the line
sx126x_mod_params_lora_t mod_params = {
	.sf = SX126X_LORA_SF7,
	.bw = SX126X_LORA_BW_250,
	.cr = SX126X_LORA_CR_4_5,
};

sx126x_pkt_params_lora_t pkt_params = {
	.preamble_len_in_symb = 8,
	.header_type = SX126X_LORA_PKT_EXPLICIT,
	.pld_len_in_bytes = 6,
	.crc_is_on = true,
	.invert_iq_is_on = false,
};

sx126x_pa_cfg_params_t pa_cfg=  {
	.pa_duty_cycle = 0x02,
	.hp_max        = 0x01,
//	.hp_max        = 0x07,
	.device_sel    = 0x00,
	.pa_lut        = 0x01
};

sx126x_errors_mask_t sx126x_init( const void* context ) {
	//Reset all stats
	sx126x_reset_stats( context );
	//Setting TX Clamp Config Workaround
	uint8_t readBuff;

	sx126x_read_register( context, 0x08D8, &readBuff, 1);
	readBuff |= 0x1E;
	sx126x_write_register( context, 0x08D8, &readBuff, 1);

	//Start external crystal
	sx126x_set_standby(context, SX126X_STANDBY_CFG_RC);
	sx126x_set_dio3_as_tcxo_ctrl(context, SX126X_TCXO_CTRL_3_0V, 500);

	sx126x_set_dio2_as_rf_sw_ctrl(context, true);
	sx126x_clear_device_errors(context);

	//Set packet type and frequency
	sx126x_set_pkt_type(context, SX126X_PKT_TYPE_LORA);
	sx126x_set_rf_freq(context, 915000000);

	//Set LoRa sync word, mod params, and pkt params
	sx126x_set_lora_sync_word(context, (uint8_t) 0x3444);
	sx126x_set_lora_mod_params(context, &mod_params);
	sx126x_set_lora_pkt_params(context, &pkt_params);
	//Set power amplifier config
	sx126x_set_pa_cfg(context, &pa_cfg);

	//TX config
	sx126x_set_buffer_base_address(context, sx126x_TxBaseAddress, sx126x_RxBaseAddress);
	sx126x_set_tx_params(context, 14, SX126X_RAMP_80_US);

	sx126x_errors_mask_t chipErrors;
	sx126x_get_device_errors(context, &chipErrors);

	return chipErrors;
}

uint8_t sx126x_Rx(const void* context, uint8_t* rxBuffer, uint8_t* rx_len, uint32_t timeout_uS) {
	uint8_t sx126x_errors = 0;
	sx126x_irq_mask_t irq_status = 0;

	//IRQ Config
	sx126x_errors += sx126x_clear_irq_status(context, SX126X_IRQ_ALL);
	sx126x_errors += sx126x_set_dio_irq_params(context, SX126X_IRQ_RX_DONE | SX126X_IRQ_TIMEOUT,
								SX126X_IRQ_RX_DONE | SX126X_IRQ_TIMEOUT, 0, 0);

	sx126x_errors += sx126x_set_rx(context, timeout_uS);

	do {
		sx126x_get_irq_status(context, &irq_status);
		HAL_Delay(2);
	} while ((irq_status & (SX126X_IRQ_RX_DONE | SX126X_IRQ_TIMEOUT)) == 0);

	//If done, copy over data to buffer
	if (irq_status & SX126X_IRQ_RX_DONE) {
		sx126x_rx_buffer_status_t rx_status;

		sx126x_errors += sx126x_get_rx_buffer_status(context, &rx_status);
		*rx_len = rx_status.pld_len_in_bytes;

		// Read payload
		sx126x_read_buffer(context, rx_status.buffer_start_pointer, rxBuffer, *rx_len);

	} else {
		*rx_len = 0;
		sx126x_errors += 1;
	}
	sx126x_stop_rtc(context);
	return sx126x_errors;
}

uint8_t sx126x_Tx(const void* context, uint8_t* message, uint8_t length, uint16_t timeout_uS) {
	uint8_t sx126x_errors = 0;
	uint8_t workingLength = length;
	if (workingLength > txBufferSize) workingLength = txBufferSize;

	pkt_params.pld_len_in_bytes = workingLength;
	sx126x_errors += sx126x_set_lora_pkt_params(context, &pkt_params);

	//Setup IRQ
	sx126x_errors += sx126x_clear_irq_status(context, SX126X_IRQ_ALL);
	sx126x_errors += sx126x_set_dio_irq_params(context, SX126X_IRQ_TX_DONE, SX126X_IRQ_TX_DONE, 0, 0);

	//Write to TX Buffer
	sx126x_errors += sx126x_write_buffer(context, sx126x_TxBaseAddress, message, workingLength);

	sx126x_errors += sx126x_set_tx(context, timeout_uS);

	return sx126x_errors;
}

sx126x_errors_mask_t sx126x_checkTx(const void* context) {
	sx126x_errors_mask_t chipErrors;
	sx126x_get_device_errors(context, &chipErrors);

	return !(chipErrors & SX126X_IRQ_TX_DONE);
}

sx126x_status_t sx126x_clearTxBuffer(const void* context) {
	uint8_t dummmyTxt[txBufferSize] = {0};
	return sx126x_write_buffer(context, sx126x_TxBaseAddress, dummmyTxt, txBufferSize);
}

sx126x_status_t sx126x_clearRxBuffer(const void* context) {
	uint8_t dummmyTxt[rxBufferSize] = {0};
	return sx126x_write_buffer(context, sx126x_RxBaseAddress, dummmyTxt, rxBufferSize);
}

sx126x_status_t sx126x_clearAllBuffer(const void* context) {
	uint8_t dummmyTxt[sx126x_bufferSize] = {0};
	return sx126x_write_buffer(context, sx126x_TxBaseAddress, dummmyTxt, sx126x_bufferSize);
}

