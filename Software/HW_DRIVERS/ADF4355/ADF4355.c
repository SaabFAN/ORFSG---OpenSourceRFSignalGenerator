/**
 * @file ADF4355.c
 * @brief Direct-SPI frequency synthesizer driver for the ADF4355/ADF5355 family.
 *
 * The configuration mirror is assembled from the PFD, N, FRAC1, MOD2, RF
 * divider, and calibration fields. Initialization writes Register 12 through
 * Register 0; frequency updates use the counter-reset sequence. Register
 * words are sent MSB first and latched on the rising edge of LE.
 *
 * Created on: Aug 23, 2020
 * Author: voyag
 */

#include "ADF4355.h"

/**
 * @brief Configuration mirror and register values for the ADF4355.
 *
 * The configuration mirror is assembled from the PFD, N, FRAC1, MOD2, RF
 * divider, and calibration fields. Initialization writes Register 12 through
 * Register 0; frequency updates use the counter-reset sequence. Register
 * words are sent MSB first and latched on the rising edge of LE.
 */
ADF_CONF adf_config;

/** @brief External SPI handle used to transmit register words to the chip. */
extern SPI_HandleTypeDef hspi2;

/** @brief Flag indicating that the ADF4355 has been successfully set up (0x01) or not (0x00). */
unsigned char setup_complete = 0x00;

/**
 * @brief Convert a desired output frequency into register values.
 * @param frequency Desired output frequency in Hz.
 */
void ADF4355_ConvertFreq(double frequency);

/**
 * @brief Write all registers to the chip.
 * @return HAL_OK on success, HAL_ERROR on SPI failure.
 */
HAL_StatusTypeDef ADF4355_WriteData(void);

/**
 * @brief Write a single 32-bit register word to the chip.
 * @param adfreg Assembled register value (last 4 bits are the register address).
 * @return HAL_OK on success, HAL_ERROR on SPI failure.
 */
HAL_StatusTypeDef ADF4355_WriteRegister(uint32_t adfreg);

/**
 * @brief Write only the registers needed for a partial update.
 * @param mode Update mode (FREQ_UPDATE, PHASE_UPDATE, or AMPLITUDE_UPDATE).
 * @return HAL_OK on success, HAL_ERROR on invalid mode or SPI failure.
 */
HAL_StatusTypeDef ADF4355_WriteDataLite(uint8_t mode);
//#define ADF_DEBUG

/**
 * @brief Initialize or reinitialize the ADF4355/ADF5355 synthesizer.
 *
 * Sets up the chip with standard values (output ON, frequency 100 MHz for
 * debug purposes). Requires the reference frequency, mode, and MOD2 value.
 *
 * @param startup ADF_COLDSTART performs a cold configuration; ADF_WARMSTART
 *        retains the previously calculated configuration.
 * @param refCLK Reference frequency in Hz (must be >= 10 MHz).
 * @param mode Output mode used by this driver.
 * @param MOD2 Auxiliary fractional modulus, clamped to the 2–16383 range.
 * @return HAL_OK when setup and all SPI writes succeed.
 */
HAL_StatusTypeDef ADF4355_Setup(uint8_t startup, long refCLK, uint8_t mode,
		int MOD2) {
	adf_config.ERROR = 0x00;
	if (refCLK < 10000000) {
		adf_config.ERROR = 0xF0;
		return HAL_ERROR;
	}
	switch (setup_complete) {
	case 0x01:
		break;
	default:
		startup = 0x01;	// Setup has not been completed, set Startup to true to make sure the chip is being set up correctly.
		break;
	}
	switch (startup) {
	case 0x01: // This is the first time we're running the Setup - ADF4355-Configuration needs to be set up.
		if (refCLK < 10000000) {
			adf_config.ERROR = 0xF0; // Save the REFERENCE-ERROR and
			return HAL_ERROR;
		}
		adf_config = (ADF_CONF){0};
		adf_config.REFCLK = refCLK;
		adf_config.AMPLITUDE = 0;	// Set Amplitude to lowest possible value
		adf_config.MODE = mode;	// Store the supplied Mode in the Mode-Variable
		adf_config.MOD1 = 16777216;	// MOD1 (Constant)

		adf_config.R0_PRESCAL = 0;	// Set Prescaler to 4/5 Mode
		adf_config.R0_AUTOCAL = 1;	// Enable the Autocalibration
		adf_config.R0_Nmin = 23;
		// TODO: Split the MOD2-Value to have the MSB and LSB-Value
		if (MOD2 <= 2) {
			adf_config.R2_MOD2_LSB = 2;	// Default-Value for MOD2
		} else {
			adf_config.R2_MOD2_LSB = (MOD2 > 16383) ? 16383 : MOD2;
		}
		adf_config.MOD2 = adf_config.R2_MOD2_LSB;	// MOD2 Value (Defines the Channel-Spacing)

		adf_config.R4_MUXOUT = 6;	// Set the MUXOUT to Digital Lock-Detect
		adf_config.R4_REFDOUBLE = 1;	// Enable the Doubler
		adf_config.R4_REFDIV2 = 1;// Enable the divider to have 50% DutyCycle in the RefCLK
		adf_config.R4_RCOUNTER = 1;	// Counter to 1 - Disables any further division of RefCLK
		adf_config.R4_DOUBLEBUF = 1;// Double Buffer enabled - Avoids partial updates of the data and undesired behavior
		adf_config.R4_CHGPUMP = 0x0A;	// Set Charge-Pump to 3.3mA
		adf_config.R4_REFMODE = 1;	// Differential Reference Select
		adf_config.R4_MUXLOG = 1;	// Muxout set to 3.3V-Levels
		adf_config.R4_PDPOLA = 1;	// Positive Polarity Phase Detector
		adf_config.R4_PWRDN = 0;	// Powerdown Disabled
		adf_config.R4_CP3STATE = 0;	// Chargepump 3State Disabled
		adf_config.R4_COUNTRES = 0;	// Countreset disabled
		// Calculate the PFD-Frequency
		adf_config.PFD = ((adf_config.REFCLK * (adf_config.R4_REFDOUBLE + 1))
				/ (adf_config.R4_REFDIV2 + 1)) / adf_config.R4_RCOUNTER;
		if (adf_config.PFD > 125000000.0) {
			adf_config.ERROR = 0xF0;
			return HAL_ERROR;
		}

		adf_config.REG5 = 0x00800025; // // REGISTER 5 IS RESERVED AND NEEDS TO BE SET TO 0x00800025

		adf_config.R6_BLEED_POLARITY = 1;
		adf_config.R6_GATED_BLEED = 1;
		adf_config.R6_NEGATIVE_BLEED = 1;
		adf_config.R6_RFOUTB_SELECT = 0;
		adf_config.R6_FEEDBACK_SELECT = 1;
		adf_config.R6_RF_DIV_SEL = 6;
		adf_config.R6_BLEED_CURRENT = 29;	// Default-Value for N = 23
		adf_config.R6_MUTE_TILL_LOCK = 0;// Mute till Lock OFF - Makes debugging easier
		adf_config.R6_AUXRF_ENABLE = 1;		// Enable RFOUT_B
		adf_config.R6_AUXRF_PWR = 3;		// Full Power for RFOUT_B
		adf_config.R6_RFOUT_ENABLE = 1;		// RFOUT_A ENABLE
		adf_config.R6_RFOUT_PWR = 3;		// Full power for RFOUT_A

		adf_config.R7_LE_SYNC_EDGE = 0;
		adf_config.R7_LE_SYNC = 1;
		adf_config.R7_LDC = 2; 	// 2048 Cycles until LOCK-DETECT = TRUE
		adf_config.R7_LOL_MODE = 0;	// Disable LOL-Mode since Differential Reference is used
		adf_config.R7_LDP = 3;
		adf_config.R7_LDM = 0;	// Set to 1 if using a Integer-N

		adf_config.REG8 = 0x102D0428; // ADF4355/ADF5355 reserved register value

		adf_config.R9_VCO_BAND_DIV =
				(int) ((adf_config.PFD / 2400000.0) + 0.999999);
		if (adf_config.R9_VCO_BAND_DIV < 1) {
			adf_config.R9_VCO_BAND_DIV = 1;
		} else if (adf_config.R9_VCO_BAND_DIV > 255) {
			adf_config.R9_VCO_BAND_DIV = 255;
		}
		adf_config.R9_TIMEOUT = 34;
		adf_config.R9_AUTOLVL_CAL_TIMEOUT = (int) (((0.00005 * adf_config.PFD)
				/ adf_config.R9_TIMEOUT) + 1);// Calculate the Autolevel Calibration Timeout. The result makes sure that it will take at least 50us (0.00005 seconds) before Timeout occurs
		adf_config.R9_SYNTH_LOCK_TIMEOUT = (int) (((0.00002 * adf_config.PFD)
				/ adf_config.R9_TIMEOUT) + 1);// Calculate the Synthesizer Lock Timeout. The result makes sure that it will take at least 20us (0.00002 seconds) before Timeout occurs.

		adf_config.R10_ADC_CLK_DIV =
				(int) (((adf_config.PFD / 100000.0) - 2.0) / 4.0 + 0.999999);
		if (adf_config.R10_ADC_CLK_DIV < 1) {
			adf_config.R10_ADC_CLK_DIV = 1;
		} else if (adf_config.R10_ADC_CLK_DIV > 255) {
			adf_config.R10_ADC_CLK_DIV = 255;
		}
		adf_config.R10_ADC_CONV = 1;
		adf_config.R10_ADC_ENABLE = 1;

		adf_config.REG11 = 0x0061300B; // ADF4355/ADF5355 reserved register value

		adf_config.R12_PHASE_RESYNC_CLK_DIV = (int) (0.01 * adf_config.PFD);

		adf_config.R13_FRAC2_MSB = 0;
		adf_config.R13_MOD2_MSB = 0;
		break;
	case 0x00: // Chip has already been set up. No need for all the config-data to be set up again.
		break;
	default:

		break;
	}

	ADF4355_ConvertFreq(56250000);
#ifdef ADF_DEBUG
	// Send Precalculated Register-Values from the Evaluation Board-Software to the Chip
	adf_config.REG0 = 0x200640;
	adf_config.REG1 = 0x1;
	adf_config.REG2 = 0x12;
	adf_config.REG3 = 0x3;
	adf_config.REG4 = 0x3400AB84;
	adf_config.REG5 = 0x800025;
	adf_config.REG6 = 0x35C723F6;
	adf_config.REG7 = 0x60000E7;
	adf_config.REG8 = 0x15596568;
	adf_config.REG9 = 0x1910FCC9;
	adf_config.REG10 = 0xC0193A;
	adf_config.REG11 = 0x61200B;
	adf_config.REG12 = 0x15FC;
	adf_config.REG13 = 0xD;
#endif
	HAL_GPIO_WritePin(ADF4355_CS_GPIO_Port, ADF4355_CS_Pin, GPIO_PIN_SET); // ENABLE the Chip
	HAL_StatusTypeDef status = ADF4355_WriteData();
	if (status != HAL_OK) {
		adf_config.ERROR = 0xF1;
		setup_complete = 0x00;
		return status;
	}
	setup_complete = 0x01;
	return (adf_config.ERROR == 0x00) ? HAL_OK : HAL_ERROR;
}

/**
 * @brief Calculate and write a new output frequency.
 * @param frequency Desired output frequency in Hz (54 MHz to 13.6 GHz).
 * @return HAL_OK on success, HAL_ERROR on invalid frequency or SPI failure.
 */
HAL_StatusTypeDef ADF4355_SetFrequency(double frequency) {
	if (frequency < 54000000.0 || frequency > 13600000000.0) {
		adf_config.ERROR = 0xF2;
		return HAL_ERROR;
	}
	ADF4355_ConvertFreq(frequency);
	if (adf_config.ERROR != 0x00) {
		return HAL_ERROR;
	}
	HAL_StatusTypeDef status = ADF4355_WriteDataLite(FREQ_UPDATE);
	if (status != HAL_OK) {
		adf_config.ERROR = 0xF1;
		return status;
	}
	return (adf_config.ERROR == 0x00) ? HAL_OK : HAL_ERROR;
}

/**
 * @brief Set a 0–360 degree phase offset and write Register 3.
 * @param phase Phase offset in degrees (0.0 to <360.0).
 * @return HAL_OK on success, HAL_ERROR on invalid phase or SPI failure.
 */
HAL_StatusTypeDef ADF4355_SetPhase(float phase) {
	if (!(phase >= 0.0f && phase < 360.0f)) {
		adf_config.ERROR = 0xF3;
		return HAL_ERROR;
	}
	adf_config.PHASE = phase;
	adf_config.R3_PHASE_VALUE =
			(unsigned int)((double)phase * 16777216.0 / 360.0);
	adf_config.R3_PHASE_ADJUST = 1;
	adf_config.R3_SD_LOAD_RESET = 1;
	adf_config.R3_PHASE_RESYNC = 0;
	adf_config.REG3 = (unsigned int)(3 + adf_config.R3_PHASE_VALUE * (1UL << 4)
			+ adf_config.R3_PHASE_ADJUST * (1UL << 28)
			+ adf_config.R3_PHASE_RESYNC * (1UL << 29)
			+ adf_config.R3_SD_LOAD_RESET * (1UL << 30));
	HAL_StatusTypeDef status = ADF4355_WriteRegister(adf_config.REG3);
	if (status != HAL_OK) {
		adf_config.ERROR = 0xF1;
		return status;
	}
	return HAL_OK;
}

/**
 * @brief Reserved configuration readback interface.
 * @param responseBuffer Buffer receiving the configuration readback (unused).
 * @return HAL_OK.
 */
HAL_StatusTypeDef ADF4355_GetConfig(int *responseBuffer) {
	(void)responseBuffer;
	return HAL_OK;
}

/* Internal functions - Not visible to external Routines */

/**
 * @brief Convert a desired output frequency into register values.
 *
 * Calculates the RF divider, N, FRAC1, FRAC2, and assembles the 32-bit
 * register values R0–R12.
 *
 * @param frequency Desired output frequency in Hz.
 */
void ADF4355_ConvertFreq(double frequency) {
	adf_config.FREQUENCY = (double) frequency; // Desired Output-Frequency
			// Calculate the RF-Divider
	if (adf_config.FREQUENCY > 6800000000) { // ADF5355 RFOUTB doubles the fundamental VCO output.
		adf_config.FREQUENCY = adf_config.FREQUENCY / 2;
		adf_config.RFDIV = 0;
		adf_config.R6_RF_DIV_SEL = 0;
		adf_config.R6_AUXRF_ENABLE = 1;
		adf_config.R6_AUXRF_PWR = 3;
	}
	if (adf_config.FREQUENCY < 6800000000) {
		adf_config.RFDIV = 0;
		adf_config.R6_RF_DIV_SEL = 0;
	}
	if (adf_config.FREQUENCY < 3400000000) {
		adf_config.RFDIV = 2;
		adf_config.R6_RF_DIV_SEL = 1;
	}
	if (adf_config.FREQUENCY < 1700000000) {
		adf_config.RFDIV = 4;
		adf_config.R6_RF_DIV_SEL = 2;
	}
	if (adf_config.FREQUENCY < 850000000) {
		adf_config.RFDIV = 8;
		adf_config.R6_RF_DIV_SEL = 3;
	}
	if (adf_config.FREQUENCY < 425000000) {
		adf_config.RFDIV = 16;
		adf_config.R6_RF_DIV_SEL = 4;
	}
	if (adf_config.FREQUENCY < 212500000) {
		adf_config.RFDIV = 32;
		adf_config.R6_RF_DIV_SEL = 5;
	}
	if (adf_config.FREQUENCY < 106250000) {
		adf_config.RFDIV = 64;
		adf_config.R6_RF_DIV_SEL = 6;
	}

	/////////////////////////////////////////////////////////////////////////////
	//////////////////////// N and Frac1 and Frac2 calculations /////////////////
	//////////////////////// Done using double precision 64 bit /////////////////
	//////////////////////// Results agree exactly with AD demo /////////////////
	/////////////////////////////////////////////////////////////////////////////

//	double PFDFreq = adf_config.REFCLK
//			* ((1.0 + adf_config.R4_REFDOUBLE) / (adf_config.R4_RCOUNTER * (1.0 + adf_config.R4_REFDIV2))); //Phase detector frequency

	adf_config.N = ((adf_config.FREQUENCY) * adf_config.RFDIV) / adf_config.PFD; // Calculate N

	adf_config.R0_N = (int) adf_config.N;  // Turn N into integer
	adf_config.R0_N = adf_config.R0_N & 0x0000FFFF;	// Clear the first 16 bit of the N-Value to make sure
	if (adf_config.R0_N < 23) {
		adf_config.ERROR = 0xF2;
		return;
	}
	adf_config.R0_PRESCAL = (adf_config.R0_N >= 75) ? 1 : 0;

	adf_config.FRAC1 = adf_config.N - adf_config.R0_N;

	adf_config.FRAC1 = adf_config.FRAC1 * adf_config.MOD1; // Calculate Frac1: Multiply the remainder of N - Integer-Part of N with MOD1

	adf_config.R1_FRAC1 = (int) adf_config.FRAC1;  // turn Frac1 into an integer
	adf_config.R1_FRAC1 = adf_config.R1_FRAC1 & 0x00FFFFFF;	// Clear the first 8 bit of FRAC1

	adf_config.FRAC2 = adf_config.FRAC1 - adf_config.R1_FRAC1;// Subtract the Integer-Part of FRAC1 from FRAC1 to get FRAC2.

	adf_config.FRAC2 = adf_config.FRAC2 * adf_config.MOD2;// Multiply the remainder with MOD2 to get the Integer-Part of FRAC2.
// TODO: Write better Documentation, or make it faster
	adf_config.R2_FRAC2_LSB = (int) adf_config.FRAC2;// Turn FRAC2 into an Integer and store the value in the Mirrored register.
	adf_config.R13_FRAC2_MSB = (int) adf_config.FRAC2;// Turn FRAC2 into an Integer and store the value in the Mirrored register.

	adf_config.R2_FRAC2_LSB = adf_config.R2_FRAC2_LSB & 0x00003FFF; // Clear the first 18 bits of the LSB of FRAC2.
	adf_config.R13_FRAC2_MSB = adf_config.R13_FRAC2_MSB >> 18; // Clear the lowest 18 bits of the MSB of FRAC2 and shift the value RIGHT by 18 bits to align it with the register-value.

	if (adf_config.R1_FRAC1 == 0) {	// Check if the Fractional Values are 0 and if so, configure Negative Bleed and Lock Detect Mode to Integer N-Mode.
		if (adf_config.R2_FRAC2_LSB == 0) {
			adf_config.R6_NEGATIVE_BLEED = 0;
			adf_config.R7_LDM = 1;
		}
	} else {
		adf_config.R6_NEGATIVE_BLEED = 1;
		adf_config.R7_LDM = 0;
	}

	////////////////// Set 32 bit register values R0 to R12 ///////////////////////////

	adf_config.REG0 = (unsigned int) (0 + adf_config.R0_N * (1UL << 4)
			+ adf_config.R0_PRESCAL * (1UL << 20)
			+ adf_config.R0_AUTOCAL * (1UL << 21));

	adf_config.REG1 = (unsigned int) (1 + adf_config.R1_FRAC1 * (1UL << 4));

	adf_config.REG2 = (unsigned int) (2 + adf_config.R2_MOD2_LSB * (1UL << 4)
			+ adf_config.R2_FRAC2_LSB * (1UL << 18));

	adf_config.REG3 = (unsigned int) (3 + adf_config.R3_PHASE_VALUE * (1UL << 4)
			+ adf_config.R3_PHASE_ADJUST * (1UL << 28)
			+ adf_config.R3_PHASE_RESYNC * (1UL << 29)
			+ adf_config.R3_SD_LOAD_RESET * (1UL << 30));

	adf_config.REG4 = (unsigned int) (4 + adf_config.R4_COUNTRES * (1UL << 4)
			+ adf_config.R4_CP3STATE * (1UL << 5)
			+ adf_config.R4_PWRDN * (1UL << 6) + adf_config.R4_PDPOLA * (1UL << 7)
			+ adf_config.R4_MUXLOG * (1UL << 8)
			+ adf_config.R4_REFMODE * (1UL << 9)
			+ adf_config.R4_CHGPUMP * (1UL << 10)
			+ adf_config.R4_DOUBLEBUF * (1UL << 14)
			+ adf_config.R4_RCOUNTER * (1UL << 15)
			+ adf_config.R4_REFDIV2 * (1UL << 25)
			+ adf_config.R4_REFDOUBLE * (1UL << 26)
			+ adf_config.R4_MUXOUT * (1UL << 27));

	adf_config.REG6 = (unsigned int) (6 + adf_config.R6_RFOUT_PWR * (1UL << 4)
			+ adf_config.R6_RFOUT_ENABLE * (1UL << 6)
			+ adf_config.R6_AUXRF_PWR * (1UL << 7)
			+ adf_config.R6_AUXRF_ENABLE * (1UL << 9)
			+ adf_config.R6_MUTE_TILL_LOCK * (1UL << 11)
			+ adf_config.R6_BLEED_CURRENT * (1UL << 13)
			+ adf_config.R6_RF_DIV_SEL * (1UL << 21)
			+ adf_config.R6_FEEDBACK_SELECT * (1UL << 24)
			+ adf_config.R6_RFOUTB_SELECT * (1UL << 25)
			+ 1UL * (1UL << 26) + 1UL * (1UL << 28)
			+ adf_config.R6_NEGATIVE_BLEED * (1UL << 29)
			+ adf_config.R6_GATED_BLEED * (1UL << 30)
			+ adf_config.R6_BLEED_POLARITY * (1UL << 31));

	adf_config.REG7 = (unsigned int) (7 + adf_config.R7_LDM * (1UL << 4)
			+ adf_config.R7_LDP * (1UL << 5) + adf_config.R7_LOL_MODE * (1UL << 7)
			+ adf_config.R7_LDC * (1UL << 8) + adf_config.R7_LE_SYNC * (1UL << 25)
			+ 1UL * (1UL << 26) + adf_config.R7_LE_SYNC_EDGE * (1UL << 27));

	//REGISTER 8 IS RESERVED AND NEEDS TO BE SET TO 0x102D0428 (ADF4355) or 0x15596568 (ADF4356)

	adf_config.REG9 = (unsigned int) (9 + adf_config.R9_SYNTH_LOCK_TIMEOUT * (1UL << 4)
			+ adf_config.R9_AUTOLVL_CAL_TIMEOUT * (1UL << 9)
			+ adf_config.R9_TIMEOUT * (1UL << 14)
			+ adf_config.R9_VCO_BAND_DIV * (1UL << 24));

	adf_config.REG10 = (unsigned int) (10 + adf_config.R10_ADC_ENABLE * (1UL << 4)
			+ adf_config.R10_ADC_CONV * (1UL << 5)
			+ adf_config.R10_ADC_CLK_DIV * (1UL << 6) + 1UL * (1UL << 22)
			+ 1UL * (1UL << 23));

	// REGISTER 11 IS RESERVED AND NEEDS TO BE SET TO 0x0061300B in case of a ADF4355 and 0x61200B in case of a ADF4356

	adf_config.REG12 = (unsigned int) (12 + 0x5F * (1UL << 4)
			+ (uint32_t)(adf_config.R12_PHASE_RESYNC_CLK_DIV & 0xFFFF) * (1UL << 12));

	adf_config.REG13 = (unsigned int) (13 + adf_config.R13_MOD2_MSB * (1UL << 4)
			+ adf_config.R13_FRAC2_MSB * (1UL << 18));

#ifdef ADF_DEBUG
	// Send Precalculated Register-Values from the Evaluation Board-Software to the Chip
	adf_config.REG0 = 0x200A50;
	adf_config.REG1 = 0x1;
	adf_config.REG2 = 0x1902;
	adf_config.REG3 = 0x3;
	adf_config.REG4 = 0x3400C984;
	adf_config.REG5 = 0x800025;
	adf_config.REG6 = 0x75C20386;
	adf_config.REG7 = 0x60000E7;
	adf_config.REG8 = 0x15596568;
	adf_config.REG9 = 0x1910FCC9;
	adf_config.REG10 = 0xC0193A;
	adf_config.REG11 = 0x61200B;
	adf_config.REG12 = 0x7FFFF5FC;
	adf_config.REG13 = 0xD;
#endif
}

/**
 * @brief Write all registers to the chip, Register 12 through Register 0.
 * @return HAL_OK on success, HAL_ERROR on SPI failure.
 */
HAL_StatusTypeDef ADF4355_WriteData(void) {
	HAL_StatusTypeDef status;
	status = ADF4355_WriteRegister(adf_config.REG12);
	if (status != HAL_OK) return status;
	//HAL_Delay(1);
	status = ADF4355_WriteRegister(adf_config.REG11);
	if (status != HAL_OK) return status;
	//HAL_Delay(1);
	status = ADF4355_WriteRegister(adf_config.REG10);
	if (status != HAL_OK) return status;
	//HAL_Delay(1);
	status = ADF4355_WriteRegister(adf_config.REG9);
	if (status != HAL_OK) return status;
	//HAL_Delay(1);
	status = ADF4355_WriteRegister(adf_config.REG8);
	if (status != HAL_OK) return status;
	//HAL_Delay(1);
	status = ADF4355_WriteRegister(adf_config.REG7);
	if (status != HAL_OK) return status;
	//HAL_Delay(1);
	status = ADF4355_WriteRegister(adf_config.REG6);
	if (status != HAL_OK) return status;
	//HAL_Delay(1);
	status = ADF4355_WriteRegister(adf_config.REG5);
	if (status != HAL_OK) return status;
	//HAL_Delay(1);
	status = ADF4355_WriteRegister(adf_config.REG4);
	if (status != HAL_OK) return status;
	//HAL_Delay(1);
	status = ADF4355_WriteRegister(adf_config.REG3);
	if (status != HAL_OK) return status;
	//HAL_Delay(1);
	status = ADF4355_WriteRegister(adf_config.REG2);
	if (status != HAL_OK) return status;
	//HAL_Delay(1);
	status = ADF4355_WriteRegister(adf_config.REG1);
	if (status != HAL_OK) return status;
	// TODO: Calculate the Wait-Time: 16/ADF4355_ADC-CLK
	HAL_Delay(4);
	status = ADF4355_WriteRegister(adf_config.REG0);
	HAL_GPIO_WritePin(ADF4355_CS_GPIO_Port, ADF4355_CS_Pin, GPIO_PIN_SET); // DeSelect the Chip
	return status;
}

/**
 * @brief Update only the registers needed for a partial update.
 * @param mode Update mode (FREQ_UPDATE, PHASE_UPDATE, or AMPLITUDE_UPDATE).
 * @return HAL_OK on success, HAL_ERROR on invalid mode or SPI failure.
 */
HAL_StatusTypeDef ADF4355_WriteDataLite(uint8_t mode) {
	switch (mode) {
	case FREQ_UPDATE:// Update the Frequency - See Datasheet for the Register-Sequence
		{
			HAL_StatusTypeDef status;
			uint32_t reg4_reset = adf_config.REG4
					| (1UL << 4);
			uint32_t reg0_autocal_off = adf_config.REG0
					& ~(1UL << 21);
			status = ADF4355_WriteRegister(adf_config.REG10);
			if (status != HAL_OK) return status;
			status = ADF4355_WriteRegister(reg4_reset);
			if (status != HAL_OK) return status;
			status = ADF4355_WriteRegister(adf_config.REG6);
			if (status != HAL_OK) return status;
			status = ADF4355_WriteRegister(adf_config.REG2);
			if (status != HAL_OK) return status;
			status = ADF4355_WriteRegister(adf_config.REG1);
			if (status != HAL_OK) return status;
			status = ADF4355_WriteRegister(reg0_autocal_off);
			if (status != HAL_OK) return status;
			status = ADF4355_WriteRegister(adf_config.REG4);
			if (status != HAL_OK) return status;
			HAL_Delay(1);
			status = ADF4355_WriteRegister(adf_config.REG0);
			return status;
		}
	case PHASE_UPDATE:// Update the Phase-Angle - Only Register 3 needs to be sent
		return ADF4355_WriteRegister(adf_config.REG3);
	case AMPLITUDE_UPDATE:// Update the Amplitude - Only Register 6 Needs to be sent
		return ADF4355_WriteRegister(adf_config.REG6);
	default:
		return HAL_ERROR;
	}
}

/**
 * @brief Write a single 32-bit register word to the chip.
 *
 * Splits the value into 4 bytes, sends them MSB first over SPI2, and latches
 * the input register on the rising edge of LE.
 *
 * @param adfreg Assembled register value (last 4 bits are the register address).
 * @return HAL_OK on success, HAL_ERROR on SPI failure.
 */
HAL_StatusTypeDef ADF4355_WriteRegister(uint32_t adfreg) {
	uint8_t buf[4];
	uint32_t word = adfreg;
	for (int i = 0; i < 4; i++) {
		buf[3 - i] = (uint8_t) (word >> (i * 8));	// Split the value into 4 Bytes
	}
	HAL_GPIO_WritePin(ADF4355_LE_GPIO_Port, ADF4355_LE_Pin, GPIO_PIN_RESET);// SELECT THE CHIP / PRIME THE INPUT-REGISTER
	HAL_StatusTypeDef status = HAL_SPI_Transmit(&hspi2, buf, 4, 800);// Send the Data to the Chip via SPI2
	HAL_GPIO_WritePin(ADF4355_LE_GPIO_Port, ADF4355_LE_Pin, GPIO_PIN_SET);// DESELECT THE CHIP AND LOAD THE INPUT-REGISTER INTO THE INTERNAL REGISTER SPECIFIED BY THE 4 LSB
	return status;
}
