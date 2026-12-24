/*
 * AD9957.c
 *
 *  Created on: Aug 23, 2020
 *      Author: voyag
 */

/**
 * @file AD9957.c
 * @brief Direct-SPI hardware driver for the Analog Devices AD9957.
 *
 * The driver mirrors the AD9957 configuration and output-register values in
 * #ad9957_config and #reg.  Setup routines calculate a configuration image,
 * register assembly functions encode that image according to the AD9957
 * register layout, and SPI functions transfer the encoded instruction/data
 * words to the device.
 *
 * The control sequence is:
 * -# set the reference clock and one of the QDUC, single-tone, IDAC, or
 *    power-down operating modes;
 * -# assert reset and I/O-reset pins to establish a known device state;
 * -# calculate the system clock, frequency tuning word, phase word, and
 *    amplitude scale factor;
 * -# assemble the configuration registers and active profile registers; and
 * -# transfer the words through SPI2, pulsing I/O update after the write.
 *
 * SPI writes use the AD9957 instruction byte followed by MSB-first register
 * data.  Forty-eight-bit RAM-segment registers and sixty-four-bit profile
 * registers require special splitting of their high and low words.  The
 * independent FPGA interface is not configured or controlled by this file.
 */

#include "AD9957.h"

/** @brief Mirrored AD9957 operating and register-assembly configuration. */
AD9957_CONF ad9957_config;
/** @brief Runtime single-tone and QDUC values supplied by the application. */
AD9957_DATA data;
/** @brief Encoded AD9957 register values prepared for SPI transmission. */
AD9957_REG reg;
/** @brief Status of the most recently executed setup operation. */
HAL_StatusTypeDef error;
extern SPI_HandleTypeDef hspi2;

/**
 * @brief Assemble AD9957 register values and transmit the requested update set.
 * @param UpdateMode 0xFF for configuration, 0x01 for a profile update.
 * @param profile Profile-register instruction address used by an update.
 * @return HAL status of the generated register transfers.
 *
 * Each register field is positioned into the appropriate AD9957 bit field.
 * Full setup writes CFR1, CFR2, CFR3, auxiliary DAC, and I/O-update registers.
 * Profile updates write amplitude and the selected 64-bit profile register.
 */
HAL_StatusTypeDef AD9957_GenerateRegisters(uint8_t UpdateMode,
		uint8_t profile);
/** @brief Encode and transmit one AD9957 register. */
HAL_StatusTypeDef AD9957_WriteRegister(uint8_t regAddr);
/** @brief Read one 32-bit AD9957 register. */
HAL_StatusTypeDef AD9957_ReadRegister(uint32_t *dataTarget, uint8_t regAddr);

/**
 * @brief Reset and configure the AD9957.
 * @param refCLK Reference-clock frequency in Hz; currently 20000000 only.
 * @param chip_mode One of AD_QDUC, AD_ST, AD_IDAC, or AD_OFF.
 * @param int_RAM_mode Must be AD_RAM_OFF; RAM playback is not implemented.
 * @return HAL status; HAL_TIMEOUT means PLL lock was not observed.
 *
 * This function selects the DAC operating mode, derives SYSCLK as REFCLK times
 * the PLL multiplier, pulses the hardware reset and I/O-reset signals, creates
 * the default output values, writes the configuration registers, and checks
 * the PLL lock indicator.
 */
HAL_StatusTypeDef AD9957_Setup(long refCLK, uint8_t chip_mode,
		uint8_t int_RAM_mode) {
	if (refCLK != AD_MIN_REF_CLK || int_RAM_mode != AD_RAM_OFF ||
			(chip_mode != AD_QDUC && chip_mode != AD_ST &&
			 chip_mode != AD_IDAC && chip_mode != AD_OFF)) {
		return error = HAL_ERROR;
	}
	ad9957_config = (AD9957_CONF){0};
	reg = (AD9957_REG){0};
	error = HAL_OK;
	ad9957_config.REFCLK = refCLK;
	ad9957_config.CFR1_OP_MODE = chip_mode == AD_OFF ? AD_ST : chip_mode;
	ad9957_config.CFR1_SDIO_IN_ONLY = 1;
	ad9957_config.CFR1_DAC_PWRDN = chip_mode == AD_OFF;
	ad9957_config.CFR2_EN_PROFILE_REG_ASF_SRC = chip_mode == AD_ST;
	ad9957_config.CFR2_SYNC_CLK_EN = 1;
	ad9957_config.CFR2_PDCLK_ENABLE = 1;
	ad9957_config.CFR2_SYNC_TIMING_VAL_DISABLE = 1;
	ad9957_config.CFR3_DRV0 = 1;
	ad9957_config.CFR3_VCO_SELECT = 5;
	ad9957_config.CFR3_ICP = 3;
	ad9957_config.CFR3_REFCLK_DIV_RESET = 1;
	ad9957_config.CFR3_PLL_ENABLE = 1;
	ad9957_config.CFR3_N = 50;
	ad9957_config.FSC = 0x7F;
	ad9957_config.AMP_RAMP_RATE = 128;
	ad9957_config.AMP_ASF = 0x3FFF;
	/* At 1 GHz, the CCI interpolation factor must be at least two. */
	ad9957_config.QDUC_CCI_INTERPOLATION_RATE = 2;
	ad9957_config.QDUC_OSK = 0x80;
	HAL_GPIO_WritePin(AD9957_IOUP_GPIO_Port, AD9957_IOUP_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(AD9957_RESET_GPIO_Port, AD9957_RESET_Pin, GPIO_PIN_SET);	// RESET the Chip
	HAL_Delay(1);
	HAL_GPIO_WritePin(AD9957_RESET_GPIO_Port, AD9957_RESET_Pin, GPIO_PIN_RESET);	// End the Reset-Condition, put chip back into working-mode.
	HAL_GPIO_WritePin(AD9957_IORESET_GPIO_Port, AD9957_IORESET_Pin, GPIO_PIN_SET);	// RESET the Chip's IO-Statemachine
	HAL_Delay(1);
	HAL_GPIO_WritePin(AD9957_IORESET_GPIO_Port, AD9957_IORESET_Pin, GPIO_PIN_RESET);	// Clear RESET of IO-Statemachine
	ad9957_config.IOUPDATE_RATE = 0xFFFFFFFF;
	ad9957_config.SYSCLK = ad9957_config.REFCLK * ad9957_config.CFR3_N;
	AD9957_CWAmplitude(0.9);
	AD9957_CWPhase(90.0);
	AD9957_CWFreq(50000000);
	error = AD9957_GenerateRegisters(0xFF, PROFILE_0);
	if (error != HAL_OK) {
		return error;
	}
	for (int i = 0; i < 8; i++) {
		error = AD9957_GenerateRegisters(0x01, PROFILE_0 + i);
		if (error != HAL_OK) {
			return error;
		}
	}
	for (int i = 0; i < 100; i++) {
		if (AD9957_PLLCheck() == HAL_OK) {
			return error = HAL_OK;
		}
		HAL_Delay(1);
	}
	return error = HAL_TIMEOUT;
}

/**
 * @brief Check the AD9957 PLL lock input.
 * @retval HAL_OK PLL_LOCK is asserted.
 * @retval HAL_ERROR PLL_LOCK is not asserted.
 */
HAL_StatusTypeDef AD9957_PLLCheck() {
	if (HAL_GPIO_ReadPin(AD9957_PLL_LOCK_GPIO_Port, AD9957_PLL_LOCK_Pin)
			== GPIO_PIN_SET) {
		return HAL_OK;
	} else {
		return HAL_ERROR;
	}
}

/**
 * @brief Calculate and store the frequency-tuning word for a continuous-wave
 *        frequency.
 * @param frequency Requested output frequency in Hz.
 * @return HAL_ERROR for invalid input; otherwise the stored driver status.
 *
 * FTW = frequency / SYSCLK * 2^32, clipped to the 32-bit register range.
 */
HAL_StatusTypeDef AD9957_CWFreq(int frequency) {
	if (frequency < 0 || ad9957_config.SYSCLK <= 0.0) {
		return HAL_ERROR;
	}
	uint64_t ftw = (uint64_t)(((double)(uint32_t)frequency
			* 4294967296.0) / ad9957_config.SYSCLK);
	if (ftw > UINT32_MAX) {
		ftw = UINT32_MAX;
	}
	ad9957_config.ST_FTW = (uint32_t)ftw;
	ad9957_config.QDUC_FTW = ad9957_config.ST_FTW;
	return error;
}

/**
 * @brief Calculate and store the continuous-wave amplitude scale factor.
 * @param amplitude Output amplitude from 0.0 (off) to 1.0 (full scale).
 * @return HAL_ERROR for invalid input; otherwise the stored driver status.
 */
HAL_StatusTypeDef AD9957_CWAmplitude(float amplitude) {
	if (!(amplitude >= 0.0f && amplitude <= 1.0f)) {
		return HAL_ERROR;
	}
	ad9957_config.ST_ASF = (uint16_t)(16383.0f * amplitude);
	return error;
}

/**
 * @brief Calculate and store the single-tone phase offset word.
 * @param phase Phase offset in degrees in the range [0, 360).
 * @return HAL_ERROR for invalid input; otherwise the stored driver status.
 */
HAL_StatusTypeDef AD9957_CWPhase(float phase) {
	if (!(phase >= 0.0f && phase < 360.0f)) {
		return HAL_ERROR;
	}
	ad9957_config.ST_POW = (unsigned int)((double)phase * 65536.0 / 360.0);
	return error;
}

/**
 * @brief Fill the AD9957 internal RAM using an application-supplied buffer.
 * @param databuffer Samples or configuration words to place in internal RAM.
 * @return HAL_ERROR because the required length and segment are unspecified.
 *
 * @note This implementation is currently a placeholder; it does not perform
 *       SPI transfers or write to the AD9957 RAM register.
 */
HAL_StatusTypeDef AD9957_FillIntRAM(int *databuffer) {
	(void)databuffer;
	return HAL_ERROR;
}

/**
 * @brief Assemble AD9957 register values and transmit the requested update set.
 * @param UpdateMode 0xFF for configuration, 0x01 for a profile update.
 * @param profile Profile-register instruction address used by an update.
 * @return HAL status of the generated register transfers.
 */
HAL_StatusTypeDef AD9957_GenerateRegisters(uint8_t UpdateMode,
		uint8_t profile) {
	switch (UpdateMode) {
	case 0xFF:
		reg.REG_CFR1 = ((uint32_t)ad9957_config.CFR1_RAM_EN << 31)
				| ((uint32_t)ad9957_config.CFR1_RAM_PB_DEST << 28)
				| ((uint32_t)ad9957_config.CFR1_OP_MODE << 24)
				| ((uint32_t)ad9957_config.CFR1_MAN_OSK_CTRL << 23)
				| ((uint32_t)ad9957_config.CFR1_INV_SINC_FILT << 22)
				| ((uint32_t)ad9957_config.CFR1_CLEAR_CCI << 21)
				| ((uint32_t)ad9957_config.CFR1_SEL_DDS_OUTPUT << 16)
				| ((uint32_t)ad9957_config.CFR1_AUTOCLR_PHASE_ACCU << 13)
				| ((uint32_t)ad9957_config.CFR1_CLR_PHASE_ACCU << 11)
				| ((uint32_t)ad9957_config.CFR1_LOAD_ARR_IOUP << 10)
				| ((uint32_t)ad9957_config.CFR1_OSK_ENABLE << 9)
				| ((uint32_t)ad9957_config.CFR1_OSK_AUTO << 8)
				| ((uint32_t)ad9957_config.CFR1_DIGI_PWRDN << 7)
				| ((uint32_t)ad9957_config.CFR1_DAC_PWRDN << 6)
				| ((uint32_t)ad9957_config.CFR1_REFCLK_IN_PWRDN << 5)
				| ((uint32_t)ad9957_config.CFR1_AUXDAC_PWRDN << 4)
				| ((uint32_t)ad9957_config.CFR1_EXT_PWRDN_MODE << 3)
				| ((uint32_t)ad9957_config.CFR1_AUTO_PWRDN << 2)
				| ((uint32_t)ad9957_config.CFR1_SDIO_IN_ONLY << 1)
				| ad9957_config.CFR1_LSB_FIRST;
		reg.REG_CFR2 = ((uint32_t)ad9957_config.CFR2_BLACKFIN_ACTIVE << 31)
				| ((uint32_t)ad9957_config.CFR2_BLACKFIN_BIT_ORDER << 30)
				| ((uint32_t)ad9957_config.CFR2_BLACKFIN_EARLY_FRAME_SYNC << 29)
				| ((uint32_t)ad9957_config.CFR2_EN_PROFILE_REG_ASF_SRC << 24)
				| ((uint32_t)ad9957_config.CFR2_INT_IOUP_ACTIVE << 23)
				| ((uint32_t)ad9957_config.CFR2_SYNC_CLK_EN << 22)
				| ((uint32_t)ad9957_config.CFR2_READ_EFF_FTW << 16)
				| ((uint32_t)ad9957_config.CFR2_IOUP_RATE_DIV << 14)
				| ((uint32_t)ad9957_config.CFR2_PDCLK_RATE << 13)
				| ((uint32_t)ad9957_config.CFR2_DATA_FORMAT << 12)
				| ((uint32_t)ad9957_config.CFR2_PDCLK_ENABLE << 11)
				| ((uint32_t)ad9957_config.CFR2_PDCLK_INVERT << 10)
				| ((uint32_t)ad9957_config.CFR2_TXENABLE_INVERT << 9)
				| ((uint32_t)ad9957_config.CFR2_Q_FIRST_DATA_PROC << 8)
				| ((uint32_t)ad9957_config.CFR2_DATA_ASSEMB_HOLD_LAST << 6)
				| ((uint32_t)ad9957_config.CFR2_SYNC_TIMING_VAL_DISABLE << 5);
		reg.REG_CFR3 = ((uint32_t)ad9957_config.CFR3_DRV0 << 28)
				| (1UL << 27)
				| ((uint32_t)ad9957_config.CFR3_VCO_SELECT << 24)
				| ((uint32_t)ad9957_config.CFR3_ICP << 19)
				| (7UL << 16)
				| ((uint32_t)ad9957_config.CFR3_REFCLK_DIV_BYPASS << 15)
				| ((uint32_t)ad9957_config.CFR3_REFCLK_DIV_RESET << 14)
				| ((uint32_t)ad9957_config.CFR3_PLL_ENABLE << 8)
				| ((uint32_t)ad9957_config.CFR3_N << 1);
		reg.REG_AUX_DAC = 0x7F00U | ad9957_config.FSC;
		reg.REG_IOUP_RATE = ad9957_config.IOUPDATE_RATE;
		reg.REG_RAMSEG0_1 = (uint16_t)ad9957_config.RAM_ADDRESS_STEP_RATE_0;
		reg.REG_RAMSEG0_0 = ((uint32_t)ad9957_config.RAM_END_ADDR_0 << 22)
				| ((uint32_t)ad9957_config.RAM_START_ADDR_0 << 6)
				| ad9957_config.RAM_PB_MODE_0;
		reg.REG_RAMSEG1_1 = (uint16_t)ad9957_config.RAM_ADDRESS_STEP_RATE_1;
		reg.REG_RAMSEG1_0 = ((uint32_t)ad9957_config.RAM_END_ADDR_1 << 22)
				| ((uint32_t)ad9957_config.RAM_START_ADDR_1 << 6)
				| ad9957_config.RAM_PB_MODE_1;
		reg.REG_AMP = ((uint32_t)ad9957_config.AMP_RAMP_RATE << 16)
				| ((uint32_t)ad9957_config.AMP_ASF << 2)
				| ad9957_config.AMP_STEP_SIZE;
		{
			const uint8_t addresses[] = {CFR1, CFR2, CFR3, AUXDAC, IOUPRATE};
			for (unsigned int i = 0; i < sizeof(addresses); ++i) {
				HAL_StatusTypeDef status = AD9957_WriteRegister(addresses[i]);
				if (status != HAL_OK) {
					return status;
				}
			}
		}
		return HAL_OK;
	case 0x01:
		// Update Only Registers for Single Tone-Mode
		reg.REG_ST1 = ((uint32_t)ad9957_config.ST_ASF << 16) | ad9957_config.ST_POW;
		reg.REG_ST0 = ad9957_config.ST_FTW;
		reg.REG_QDUC1 = ((uint32_t)ad9957_config.QDUC_CCI_INTERPOLATION_RATE << 26)
				| ((uint32_t)ad9957_config.QDUC_SPECTRAL_INVERT << 25)
				| ((uint32_t)ad9957_config.QDUC_CCI_INVERSE_BYPASS << 24)
				| ((uint32_t)ad9957_config.QDUC_OSK << 16)
				| ad9957_config.QDUC_POW;
		reg.REG_QDUC0 = ad9957_config.QDUC_FTW;
		{
			HAL_StatusTypeDef status = AD9957_WriteRegister(AMP);
			return status == HAL_OK ? AD9957_WriteRegister(profile) : status;
		}
	default:
		return HAL_ERROR;
	}
}

/**
 * @brief Encode and transmit one AD9957 configuration or profile register.
 * @param regAddr AD9957 instruction/register address.
 * @return HAL_ERROR for unsupported addresses, otherwise the SPI status.
 *
 * The function constructs an MSB-first SPI buffer and pulses I/O update only
 * after a successful transfer. HAL_Delay provides a pulse longer than one
 * SYNC_CLK period; the HAL tick must be running.
 */
HAL_StatusTypeDef AD9957_WriteRegister(uint8_t regAddr) {
	HAL_StatusTypeDef result;
	uint8_t length = 4;
	uint64_t word;
	switch (regAddr) {
	case PROFILE_7:
	case PROFILE_6:
	case PROFILE_5:
	case PROFILE_4:
	case PROFILE_3:
	case PROFILE_2:
	case PROFILE_1:
	case PROFILE_0:
		length = 8;
		if (ad9957_config.CFR1_OP_MODE == AD_ST) {
			word = ((uint64_t)reg.REG_ST1 << 32) | reg.REG_ST0;
		} else if (ad9957_config.CFR1_OP_MODE == AD_QDUC ||
				ad9957_config.CFR1_OP_MODE == AD_IDAC) {
			word = ((uint64_t)reg.REG_QDUC1 << 32) | reg.REG_QDUC0;
		} else {
			return HAL_ERROR;
		}
		break;
	case RAMSEG0:
		length = 6;
		word = ((uint64_t)reg.REG_RAMSEG0_1 << 32) | reg.REG_RAMSEG0_0;
		break;
	case RAMSEG1:
		length = 6;
		word = ((uint64_t)reg.REG_RAMSEG1_1 << 32) | reg.REG_RAMSEG1_0;
		break;
	case CFR1:
		word = reg.REG_CFR1;
		break;
	case CFR2:
		word = reg.REG_CFR2;
		break;
	case CFR3:
		word = reg.REG_CFR3;
		break;
	case AUXDAC:
		word = reg.REG_AUX_DAC;
		break;
	case AMP:
		word = reg.REG_AMP;
		break;
	case IOUPRATE:
		word = reg.REG_IOUP_RATE;
		break;
	default:
		return HAL_ERROR;
	}
	uint8_t buf[9];
	buf[0] = regAddr;
	for (uint8_t i = 0; i < length; ++i) {
		buf[1 + i] = (uint8_t)(word >> (8 * (length - 1 - i)));
	}
	HAL_GPIO_WritePin(AD9957_IORESET_GPIO_Port, AD9957_IORESET_Pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(AD9957_IORESET_GPIO_Port, AD9957_IORESET_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(AD9957_CS_GPIO_Port, AD9957_CS_Pin, GPIO_PIN_RESET); // Select the Chip (Start new transfer of data)
	HAL_GPIO_WritePin(AD9957_IOUP_GPIO_Port, AD9957_IOUP_Pin, GPIO_PIN_RESET);
	result = HAL_SPI_Transmit(&hspi2, buf, (uint16_t)(length + 1), 800);
	HAL_GPIO_WritePin(AD9957_CS_GPIO_Port, AD9957_CS_Pin, GPIO_PIN_SET);
	if (result == HAL_OK) {
		HAL_GPIO_WritePin(AD9957_IOUP_GPIO_Port, AD9957_IOUP_Pin, GPIO_PIN_SET);
		HAL_Delay(1);
		HAL_GPIO_WritePin(AD9957_IOUP_GPIO_Port, AD9957_IOUP_Pin, GPIO_PIN_RESET);
	}
	return result;
}

/**
 * @brief Read one 32-bit AD9957 register.
 * @param[out] dataTarget Receives the register value.
 * @param regAddr AD9957 register instruction address.
 * @return HAL status; the target is updated only after a successful transfer.
 *
 * The AD9957 read instruction is formed by setting bit 7 of the register
 * address.  An instruction transfer is followed by receive of four data bytes.
 */
HAL_StatusTypeDef AD9957_ReadRegister(uint32_t *dataTarget, uint8_t regAddr) {
	if (dataTarget == 0 || (regAddr != CFR1 && regAddr != CFR2 &&
			regAddr != CFR3 && regAddr != AUXDAC && regAddr != IOUPRATE &&
			regAddr != AMP && regAddr != CHIPSYNC)) {
		return HAL_ERROR;
	}
	uint8_t regReadAddr = regAddr + 0x80;
	uint8_t buf[4];
	HAL_StatusTypeDef status;
	HAL_GPIO_WritePin(AD9957_IORESET_GPIO_Port, AD9957_IORESET_Pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(AD9957_IORESET_GPIO_Port, AD9957_IORESET_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(AD9957_CS_GPIO_Port, AD9957_CS_Pin, GPIO_PIN_RESET); // Select the Chip
	status = HAL_SPI_Transmit(&hspi2, &regReadAddr, 1, 800);
	if (status == HAL_OK) {
		status = HAL_SPI_Receive(&hspi2, buf, 4, 800);
	}
	HAL_GPIO_WritePin(AD9957_CS_GPIO_Port, AD9957_CS_Pin, GPIO_PIN_SET); // Transfer over, Deselect Chip
	if (status == HAL_OK) {
		*dataTarget = ((uint32_t)buf[0] << 24)
				| ((uint32_t)buf[1] << 16)
				| ((uint32_t)buf[2] << 8)
				| (uint32_t)buf[3];
	}
	return status;
}
