/**
 * @file ADF4355.h
 * @brief Doxygen-documented interface for the ADF4355/ADF5355 frequency synthesizer driver.
 *
 * Contains the configuration mirror structure, register constants, GPIO pin
 * definitions, and the public driver function declarations.
 *
 * Created on: Aug 23, 2020
 * Author: voyag
 */

#ifndef INC_ADF4355_H_
#define INC_ADF4355_H_

#include "main.h"
#include <stdint.h>

/**
 * @brief Configuration data and mirror of the ADF4355 registers in CPU RAM.
 *
 * The last 4 bits of each 32-bit register value indicate the register address
 * and are constant.
 */
typedef struct ADF4355_Configuration{
	/** @brief Reference clock frequency for the PLL (Hz). */
	double REFCLK;
	/** @brief Phase frequency detector frequency (Hz). */
	double PFD;
	/** @brief RF divider configuration (VCOs cannot generate low frequencies, so high frequencies are divided down). */
	unsigned char RFDIV;
	/** @brief N counter configuration for the PLL. */
	double N;
	/** @brief Fractional 1 counter configuration for the PLL. */
	double FRAC1;
	/** @brief Fractional 2 counter configuration for the PLL. */
	double FRAC2;
	/** @brief Modulus 1. */
	unsigned int MOD1;
	/** @brief Modulus 2. */
	unsigned int MOD2;
	/** @brief Error variable (subroutines store error messages here). */
	uint8_t ERROR;
	/** @brief Operation mode. */
	uint8_t MODE;
	/** @brief Amplitude configuration (selects the amplitude from the chip; available: -5 dBm to +5 dBm). */
	int AMPLITUDE;
	/** @brief Currently generated frequency (Hz). */
	double FREQUENCY;
	/** @brief Currently set phase (degrees). */
	double PHASE;

	// REGISTER 0
	/** @brief Dual modulus prescaler. */
	int R0_PRESCAL;
	/** @brief Autocal select (should only be off for fixed frequency applications). */
	int R0_AUTOCAL;
	/** @brief Integer value of the fractional N PLL. */
	int R0_N;
	/** @brief Minimal value of N, determined by the prescaler value. Nmin = 23 if prescaler = 4/5 mode. */
	int R0_Nmin;

	// REGISTER 1
	/** @brief 24-bit main fractional value. */
	int R1_FRAC1;

	// REGISTER 2
	/** @brief 14-bit auxiliary fractional value. */
	int R2_FRAC2_LSB;
	/** @brief Auxiliary modulus value. */
	int R2_MOD2_LSB;

	// REGISTER 3
	/** @brief Sigma delta modulator reset enable (disable for operating modes involving phase modulation). */
	int R3_SD_LOAD_RESET;
	/** @brief Phase resync enable (only works when FRAC2 = 0 and needs PLL feedback from the divider if frequency is less than 3.4 GHz). */
	int R3_PHASE_RESYNC;
	/** @brief Phase adjust enable (a 0 here turns off phase adjust features). */
	int R3_PHASE_ADJUST;
	/** @brief Phase value in steps of 0.000021457672119140625 degrees. */
	int R3_PHASE_VALUE;

	// REGISTER 4
	/** @brief Muxout selector. */
	int R4_MUXOUT;
	/** @brief Reference doubler. */
	int R4_REFDOUBLE;
	/** @brief Reference prescaler (divide by 2). */
	int R4_REFDIV2;
	/** @brief 10-bit reference counter. */
	int R4_RCOUNTER;
	/** @brief Enable or disable double buffering. */
	int R4_DOUBLEBUF;
	/** @brief Chargepump current. */
	int R4_CHGPUMP;
	/** @brief Differential or single ended reference. */
	int R4_REFMODE;
	/** @brief MuxOUT level select (1.8 V or 3.3 V). */
	int R4_MUXLOG;
	/** @brief Phase detector polarity. */
	int R4_PDPOLA;
	/** @brief Powerdown configuration bit. */
	int R4_PWRDN;
	/** @brief Chargepump three-state. */
	int R4_CP3STATE;
	/** @brief Counter reset. */
	int R4_COUNTRES;

	// REGISTER 5
	// REGISTER 5 IS RESERVED AND NEEDS TO BE SET TO 0x00800025

	// REGISTER 6
	/** @brief Set the bleed polarity. */
	int R6_BLEED_POLARITY;
	/** @brief Gated bleed: bleed feature only enabled after lock. */
	int R6_GATED_BLEED;
	/** @brief Negative bleed enable. */
	int R6_NEGATIVE_BLEED;
	/** @brief What will be sent out at RFOUTB. */
	int R6_RFOUTB_SELECT;
	/** @brief Feedback selector: 1 = VCO, 0 = divided. */
	int R6_FEEDBACK_SELECT;
	/** @brief RF divider: 0 - 64. */
	int R6_RF_DIV_SEL;
	/** @brief Bleed current select: 3.75 uA steps from 3.75 uA up to 956.25 uA. Best value = 4 / N < Ibleed / IchargePump < 10 / N with N being the value of the feedback counter of the PFD. */
	int R6_BLEED_CURRENT;
	/** @brief Disable output until lock is achieved. */
	int R6_MUTE_TILL_LOCK;
	/** @brief Enable/disable RFOUT_B. */
	int R6_AUXRF_ENABLE;
	/** @brief Select the output power of RFOUT_B: -4 dBm (0), -1 dBm (1), +1 dBm (2), +5 dBm (3). */
	int R6_AUXRF_PWR;
	/** @brief Enable/disable RFOUT_A. */
	int R6_RFOUT_ENABLE;
	/** @brief Select the output power of RFOUT_A: -4 dBm, -1 dBm, +1 dBm, +5 dBm. */
	int R6_RFOUT_PWR;

	// REGISTER 7
	/** @brief Load enable sync edge. */
	int R7_LE_SYNC_EDGE;
	/** @brief Load enable sync: if enabled, the latch of the shift register is synchronized with the reference clock. */
	int R7_LE_SYNC;
	/** @brief Lock detect count: how many cycles until the lock detect circuit reports lock. */
	int R7_LDC;
	/** @brief Loss of lock mode: SET TO 0! Datasheet states LOL mode does not work with differential RefCLK. */
	int R7_LOL_MODE;
	/** @brief Lock detect precision: should be set to 12 ns = 11. */
	int R7_LDP;
	/** @brief Lock detect mode: set to 0 if fractional N mode is used. */
	int R7_LDM;

	// REGISTER 8:
	// REGISTER 8 IS RESERVED AND NEEDS TO BE SET TO 0x102D0428
	/** @brief Reserved register 8 value. */
	int R8;

	// REGISTER 9:
	/** @brief 8-bit divider value for VCO band division clock. Determine by: (PFD / (Band-Division * 16)) < 150 kHz. */
	unsigned char R9_VCO_BAND_DIV;
	/** @brief Timeout for VCO band division select - used as variable in the next timeout settings. */
	int R9_TIMEOUT;
	/** @brief Timeout for the VCO automatic level calibration. Configure thus: ((Timeout * ALC WAIT) / PFD Frequency) > 50 us. */
	int R9_AUTOLVL_CAL_TIMEOUT;
	/** @brief Timeout for the synthesizer lock timeout. Configure thus: ((Timeout * Synth Lock Timeout) / PFD Frequency) > 20 us. */
	int R9_SYNTH_LOCK_TIMEOUT;

	// REGISTER 10
	/** @brief Divider for the internal ADC. ADC-CLK = R counter / ADC_CLK_DIV. Configure thus: ADC_CLK_DIV = (((PFD Frequency / 100000) - 2) / 4) and round up to nearest integer. */
	int R10_ADC_CLK_DIV;
	/** @brief ADC conversion enable: a 1 here starts an ADC conversion. Always write a 1 here. */
	int R10_ADC_CONV;
	/** @brief Enable or disable the ADC. Always enable the ADC (write 1)! */
	int R10_ADC_ENABLE;

	// REGISTER 11
	// REGISTER 11 IS RESERVED AND NEEDS TO BE SET TO 0x0061300B
	/** @brief Reserved register 11 value. */
	int R11;

	// REGISTER 12
	/** @brief Timeout counter for phase resync activation. Set to: Phase Resync Cycles / PFD Frequency > PLL Lock-Time (see ADISIMPll for lock-times + experimentation). */
	int R12_PHASE_RESYNC_CLK_DIV;

	// REGISTER 13
	/** @brief MSB of the fractional 2 counter. */
	uint16_t R13_FRAC2_MSB;
	/** @brief MSB of the modulus 2 counter. */
	uint16_t R13_MOD2_MSB;

	/** @brief Assembled 32-bit register 0 value. */
	unsigned int REG0;
	/** @brief Assembled 32-bit register 1 value. */
	unsigned int REG1;
	/** @brief Assembled 32-bit register 2 value. */
	unsigned int REG2;
	/** @brief Assembled 32-bit register 3 value. */
	unsigned int REG3;
	/** @brief Assembled 32-bit register 4 value. */
	unsigned int REG4;
	/** @brief Assembled 32-bit register 5 value (reserved, fixed). */
	unsigned int REG5;
	/** @brief Assembled 32-bit register 6 value. */
	unsigned int REG6;
	/** @brief Assembled 32-bit register 7 value. */
	unsigned int REG7;
	/** @brief Assembled 32-bit register 8 value (reserved, fixed). */
	unsigned int REG8;
	/** @brief Assembled 32-bit register 9 value. */
	unsigned int REG9;
	/** @brief Assembled 32-bit register 10 value. */
	unsigned int REG10;
	/** @brief Assembled 32-bit register 11 value (reserved, fixed). */
	unsigned int REG11;
	/** @brief Assembled 32-bit register 12 value. */
	unsigned int REG12;
	/** @brief Assembled 32-bit register 13 value. */
	unsigned int REG13;
}ADF_CONF;

/** @brief Sets the DIRECT-Control: sends data through the FPGA directly to the ADF4355. */
#define ADF_DIRECT_CTRL 0xDC
/** @brief Sets the FPGA-Control: sends data to a buffer inside the FPGA and sets up the FPGA. */
#define ADF_FPGA_CTRL 0xFC

/** @brief Update mode: frequency update. */
#define FREQ_UPDATE 0xF0
/** @brief Update mode: phase update. */
#define PHASE_UPDATE 0xE0
/** @brief Update mode: amplitude update. */
#define AMPLITUDE_UPDATE 0xA0

/** @brief Cold-start startup mode. */
#define ADF_COLDSTART 0x01
/** @brief Warm-start startup mode. */
#define ADF_WARMSTART 0x00

/** @brief Active operation mode. */
#define ADF_MODE_ACT 0x01
/** @brief Standby operation mode. */
#define ADF_MODE_STDBY 0x00

/** @brief Chip chip-select pin. */
#define ADF4355_CS_Pin GPIO_PIN_13
/** @brief Chip chip-select GPIO port. */
#define ADF4355_CS_GPIO_Port GPIOE
/** @brief Load-enable pin. */
#define ADF4355_LE_Pin GPIO_PIN_14
/** @brief Load-enable GPIO port. */
#define ADF4355_LE_GPIO_Port GPIOE
/** @brief Mux pin. */
#define ADF4355_MUX_Pin GPIO_PIN_15
/** @brief Mux GPIO port. */
#define ADF4355_MUX_GPIO_Port GPIOE

/**
 * @brief Initialize or reinitialize the ADF4355/ADF5355 synthesizer.
 * @param startup ADF_COLDSTART performs a cold configuration; ADF_WARMSTART
 *        retains the previously calculated configuration.
 * @param refCLK Reference frequency in Hz.
 * @param mode Output mode used by this driver.
 * @param MOD2 Auxiliary fractional modulus, clamped to the 2–16383 range.
 * @return HAL_OK when setup and all SPI writes succeed.
 */
HAL_StatusTypeDef ADF4355_Setup(uint8_t startup, long refCLK, uint8_t mode, int MOD2);

/**
 * @brief Calculate and write a new output frequency.
 * @param frequency Desired output frequency in Hz (54 MHz to 13.6 GHz).
 * @return HAL_OK on success, HAL_ERROR on invalid frequency or SPI failure.
 */
HAL_StatusTypeDef ADF4355_SetFrequency(double frequency);

/**
 * @brief Set a 0–360 degree phase offset and write Register 3.
 * @param phase Phase offset in degrees (0.0 to <360.0).
 * @return HAL_OK on success, HAL_ERROR on invalid phase or SPI failure.
 */
HAL_StatusTypeDef ADF4355_SetPhase(float phase);

/**
 * @brief Reserved configuration readback interface.
 * @param responseBuffer Buffer receiving the configuration readback (unused).
 * @return HAL_OK.
 */
HAL_StatusTypeDef ADF4355_GetConfig(int *responseBuffer);

#endif /* INC_ADF4355_H_ */
