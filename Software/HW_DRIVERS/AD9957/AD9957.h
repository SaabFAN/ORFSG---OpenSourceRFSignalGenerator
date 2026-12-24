/**
 * @file AD9957.h
 * @brief Public interface for the AD9957 direct-SPI hardware driver.
 *
 * Declares the pin definitions, register addresses, operating-mode constants,
 * the configuration/data/register mirror structures, and the public driver
 * functions. The AD9957 is a direct digital synthesizer (DDS) with DAC output;
 * this driver programs it over SPI2 and mirrors its state in RAM.
 */

#ifndef INC_AD9957_H_
#define INC_AD9957_H_

#include "main.h"
#include <stdint.h>

// PIN - Definitions
/** @brief I/O update (IOUP) pin, GPIOE pin 8. */
#define AD9957_IOUP_Pin GPIO_PIN_8
/** @brief I/O update pin port. */
#define AD9957_IOUP_GPIO_Port GPIOE
/** @brief Chip-select pin, GPIOE pin 9. */
#define AD9957_CS_Pin GPIO_PIN_9
/** @brief Chip-select pin port. */
#define AD9957_CS_GPIO_Port GPIOE
/** @brief Hardware reset pin, GPIOE pin 10. */
#define AD9957_RESET_Pin GPIO_PIN_10
/** @brief Hardware reset pin port. */
#define AD9957_RESET_GPIO_Port GPIOE
/** @brief I/O reset pin, GPIOE pin 11. */
#define AD9957_IORESET_Pin GPIO_PIN_11
/** @brief I/O reset pin port. */
#define AD9957_IORESET_GPIO_Port GPIOE
/** @brief PLL lock indicator input, GPIOE pin 12. */
#define AD9957_PLL_LOCK_Pin GPIO_PIN_12
/** @brief PLL lock indicator input port. */
#define AD9957_PLL_LOCK_GPIO_Port GPIOE

// Register-Addresses - Registers are 32bit long unless otherwise noted
/** @brief CFR1 configuration register address. */
#define CFR1 0x00
/** @brief CFR2 configuration register address. */
#define CFR2 0x01
/** @brief CFR3 configuration register address. */
#define CFR3 0x02
/** @brief Auxiliary DAC register address. */
#define AUXDAC 0x03
/** @brief I/O update rate register address. */
#define IOUPRATE 0x04
/** @brief RAM segment 0 register address (48-bit register). */
#define RAMSEG0 0x05
/** @brief RAM segment 1 register address (48-bit register). */
#define RAMSEG1 0x06
/** @brief Amplitude register address. */
#define AMP 0x09
/** @brief Multichip synchronization register address (not used; single chip). */
#define CHIPSYNC 0x0A
/** @brief Profile 0 register address (64-bit register). */
#define PROFILE_0 0x0E
/** @brief Profile 1 register address (64-bit register). */
#define PROFILE_1 0x0F
/** @brief Profile 2 register address (64-bit register). */
#define PROFILE_2 0x10
/** @brief Profile 3 register address (64-bit register). */
#define PROFILE_3 0x11
/** @brief Profile 4 register address (64-bit register). */
#define PROFILE_4 0x12
/** @brief Profile 5 register address (64-bit register). */
#define PROFILE_5 0x13
/** @brief Profile 6 register address (64-bit register). */
#define PROFILE_6 0x14
/** @brief Profile 7 register address (64-bit register). */
#define PROFILE_7 0x15
/** @brief RAM register address (32-bit RAM word). */
#define AD9957_RAM 0x16
/** @brief Direct-control instruction address. */
#define AD_DIRECT_CTRL 0xD0
/** @brief FPGA-control instruction address. */
#define AD_FPGA_CTRL 0xF0
/** @brief QDUC operating mode. */
#define AD_QDUC 0x00
/** @brief Single-tone (ST) operating mode. */
#define AD_ST 0x01
/** @brief Alias for AD_ST (single-tone mode). */
#define AD_SINGLE_TONE AD_ST
/** @brief IDAC operating mode. */
#define AD_IDAC 0x02
/** @brief Power-down operating mode. */
#define AD_OFF 0xFF
/** @brief RAM playback destination: QDUC. */
#define AD_RAM_QDUC 0x00
/** @brief RAM playback destination: single-tone. */
#define AD_RAM_ST 0x01
/** @brief RAM playback destination: IDAC. */
#define AD_RAM_IDAC 0x02
/** @brief RAM playback disabled. */
#define AD_RAM_OFF 0xFF
/** @brief Minimum reference clock (20 MHz); used as the default REFCLK. */
#define AD_MIN_REF_CLK 20000000

/**
 * @brief Mirrored AD9957 configuration image.
 *
 * Holds every field used to assemble the AD9957 configuration and profile
 * registers. Values are computed by the driver and encoded by
 * AD9957_GenerateRegisters().
 */
typedef struct AD9957_InternalConfig {
	/** @brief Reference clock frequency in Hz (currently 20 MHz). */
	double REFCLK;
	/** @brief System clock frequency in Hz (REFCLK * CFR3_N). */
	double SYSCLK;
	/** @brief FPGA interface mode (not used by this driver). */
	uint8_t fpga_mode;

	// CFR 1 - Config-Settings
	/** @brief Enable the RAM (0 = RAM disabled). */
	unsigned char CFR1_RAM_EN;
	/** @brief RAM playback destination (0 = baseband scaling multipliers). */
	unsigned char CFR1_RAM_PB_DEST;
	/** @brief Chip operating mode; also selects the driver state. */
	unsigned char CFR1_OP_MODE;
	/** @brief Manual OSK enable control (OSK pin enable/disable). */
	unsigned char CFR1_MAN_OSK_CTRL;
	/** @brief Enable the inverse SINC filter (0 = bypassed). */
	unsigned char CFR1_INV_SINC_FILT;
	/** @brief 1 = initiate asynchronous reset of the CCI filter accumulators. */
	unsigned char CFR1_CLEAR_CCI;
	/** @brief Select SINE (1) or COSINE (0) DDS output (single-tone mode only). */
	unsigned char CFR1_SEL_DDS_OUTPUT;
	/** @brief 1 = reset phase accumulator on IOUpdate assert or profile change. */
	unsigned char CFR1_AUTOCLR_PHASE_ACCU;
	/** @brief 1 = reset phase accumulator. */
	unsigned char CFR1_CLR_PHASE_ACCU;
	/** @brief 1 = reload amplitude ramp timer on IOUpdate assert. */
	unsigned char CFR1_LOAD_ARR_IOUP;
	/** @brief OSK enable control. */
	unsigned char CFR1_OSK_ENABLE;
	/** @brief OSK automatic control. */
	unsigned char CFR1_OSK_AUTO;
	/** @brief 1 = clock to digital core disabled. */
	unsigned char CFR1_DIGI_PWRDN;
	/** @brief 1 = DAC disabled. */
	unsigned char CFR1_DAC_PWRDN;
	/** @brief 1 = REFCLK input disabled. */
	unsigned char CFR1_REFCLK_IN_PWRDN;
	/** @brief 1 = auxiliary DAC disabled. */
	unsigned char CFR1_AUXDAC_PWRDN;
	/** @brief PWRDN pin behavior: 0 = full power-down, 1 = hot standby. */
	unsigned char CFR1_EXT_PWRDN_MODE;
	/** @brief 1 = chip enters power-down when TX pin is low. */
	unsigned char CFR1_AUTO_PWRDN;
	/** @brief 1 = 3-wire mode, SDIO pin is input only. */
	unsigned char CFR1_SDIO_IN_ONLY;
	/** @brief 0 = MSB first (default; matches SPI data order). */
	unsigned char CFR1_LSB_FIRST;
	// CFR 2 - Config-Settings
	/** @brief 0 = parallel data port configured as parallel port (default). */
	unsigned char CFR2_BLACKFIN_ACTIVE;
	/** @brief Blackfin configuration parameter (unused). */
	unsigned char CFR2_BLACKFIN_BIT_ORDER;
	/** @brief Blackfin early frame sync parameter (unused). */
	unsigned char CFR2_BLACKFIN_EARLY_FRAME_SYNC;
	/** @brief 1 = enable amplitude scaling by the ASF register in the profile. */
	unsigned char CFR2_EN_PROFILE_REG_ASF_SRC;
	/** @brief 0 = internal IOUPDATE inactive. */
	unsigned char CFR2_INT_IOUP_ACTIVE;
	/** @brief 0 = SYNC_CLK off / 1 = SYNC_CLK on (debug aid). */
	unsigned char CFR2_SYNC_CLK_EN;
	/** @brief 0 = read shows FTW / 1 = read shows DDS phase accumulator input. */
	unsigned char CFR2_READ_EFF_FTW;
	/** @brief IOUpdate rate divider for internal IOUPDATE (unused). */
	unsigned char CFR2_IOUP_RATE_DIV;
	/** @brief 0 = PDCLK full speed / 1 = PDCLK half speed. */
	unsigned char CFR2_PDCLK_RATE;
	/** @brief 0 = input data is two's complement. */
	unsigned char CFR2_DATA_FORMAT;
	/** @brief 0 = PDCLK output off / 1 = PDCLK output on (default). */
	unsigned char CFR2_PDCLK_ENABLE;
	/** @brief 0 = normal (PDCLK high = Q data) / 1 = inverted. */
	unsigned char CFR2_PDCLK_INVERT;
	/** @brief 0 = logic 0 is standby, 1 is transmit. */
	unsigned char CFR2_TXENABLE_INVERT;
	/** @brief 0 = I data first, then Q data. */
	unsigned char CFR2_Q_FIRST_DATA_PROC;
	/** @brief 0 = send only 0 when TXENABLE is false / 1 = send last baseband package. */
	unsigned char CFR2_DATA_ASSEMB_HOLD_LAST;
	/** @brief Synchronization parameter (unused). */
	unsigned char CFR2_SYNC_TIMING_VAL_DISABLE;
	// CFR 3 - Config-Register
	/** @brief Controls REFCLK_OUT (see datasheet table). */
	unsigned char CFR3_DRV0;
	/** @brief Selects the VCO band (see datasheet table). */
	unsigned char CFR3_VCO_SELECT;
	/** @brief Selects charge pump current. */
	unsigned char CFR3_ICP;
	/** @brief 0 = divider selected. */
	unsigned char CFR3_REFCLK_DIV_BYPASS;
	/** @brief Active-low reset: 1 = divider operates normally. */
	unsigned char CFR3_REFCLK_DIV_RESET;
	/** @brief 0 = PLL off / 1 = PLL on. */
	unsigned char CFR3_PLL_ENABLE;
	/** @brief 7-bit modulus divider. */
	unsigned char CFR3_N;
	/** @brief PFD input doubler setting (unused). */
	unsigned char CFR3_PFD_IN_DOUBLER;
	// AUX_DAC-Register
	/** @brief Full-scale output current of the main DAC. */
	unsigned char FSC;
	// IOUpdate-Register
	/** @brief IOUpdate rate (unused; external IOUpdate is used). */
	unsigned int IOUPDATE_RATE;
	// RAM Segment-Register 0
	/** @brief RAM state-machine address step rate (segment 0). */
	unsigned int RAM_ADDRESS_STEP_RATE_0;
	/** @brief RAM state-machine end address (segment 0). */
	unsigned int RAM_END_ADDR_0;
	/** @brief RAM state-machine start address (segment 0). */
	unsigned int RAM_START_ADDR_0;
	/** @brief 3-bit playback mode for the RAM state machine (segment 0). */
	unsigned int RAM_PB_MODE_0;
	// RAM Segment-Register 1
	/** @brief RAM state-machine address step rate (segment 1). */
	unsigned int RAM_ADDRESS_STEP_RATE_1;
	/** @brief RAM state-machine end address (segment 1). */
	unsigned int RAM_END_ADDR_1;
	/** @brief RAM state-machine start address (segment 1). */
	unsigned int RAM_START_ADDR_1;
	/** @brief 3-bit playback mode for the RAM state machine (segment 1). */
	unsigned int RAM_PB_MODE_1;
	// Amplitude Scale Factor
	/** @brief Rate at which the OSK controller updates the DDS amplitude. */
	unsigned int AMP_RAMP_RATE;
	/** @brief Amplitude scale factor. */
	unsigned int AMP_ASF;
	/** @brief Step size for amplitude changes to the DDS. */
	unsigned char AMP_STEP_SIZE;
	// Multichip Sync Register
	// Not used: single chip, no synchronization with other chips.
	// Single Tone Profile Register - Each Profile contains this Register
	/** @brief Amplitude scale factor for single-tone mode. */
	uint16_t ST_ASF;
	/** @brief Phase offset word for single-tone mode. */
	unsigned int ST_POW;
	/** @brief Frequency tuning word for single-tone mode. */
	unsigned int ST_FTW;
	// QDUC Profile Register
	/** @brief CCI interpolation rate for QDUC mode. */
	unsigned char QDUC_CCI_INTERPOLATION_RATE;
	/** @brief Spectral invert selector for QDUC mode. */
	unsigned char QDUC_SPECTRAL_INVERT;
	/** @brief CCI inverse bypass selector for QDUC mode. */
	unsigned char QDUC_CCI_INVERSE_BYPASS;
	/** @brief Output scale factor for QDUC mode. */
	unsigned char QDUC_OSK;
	/** @brief Phase offset word for QDUC mode. */
	unsigned int QDUC_POW;
	/** @brief Frequency tuning word for QDUC mode (carrier frequency). */
	unsigned int QDUC_FTW;

} AD9957_CONF;
/**
 * @brief Runtime single-tone and QDUC values supplied by the application.
 *
 * Written by the public CW functions and read by internal subroutines.
 */
typedef struct AD9957_SysData {
	/** @brief Output frequency in Hz (single-tone mode). */
	double freq_singleTone;
	/** @brief Phase angle in degrees (single-tone mode). */
	double phase_singleTone;
	/** @brief Amplitude as a fraction of full scale, max 1.0 (single-tone mode). */
	double amp_singleTone;
	/** @brief Output frequency in Hz (QDUC mode). */
	double freq_qduc;
	/** @brief Phase angle in degrees (QDUC mode). */
	double phase_qduc;
	/** @brief Amplitude as a fraction of full scale, max 1.0 (QDUC mode). */
	double amp_qduc;
} AD9957_DATA;

/**
 * @brief Encoded AD9957 register values prepared for SPI transmission.
 *
 * Mirrors the register image assembled by AD9957_GenerateRegisters().
 */
typedef struct AD9957_DataWord {
	/** @brief Encoded CFR1 configuration register. */
	uint32_t REG_CFR1;
	/** @brief Encoded CFR2 configuration register. */
	uint32_t REG_CFR2;
	/** @brief Encoded CFR3 configuration register. */
	uint32_t REG_CFR3;
	/** @brief Encoded auxiliary DAC register. */
	uint32_t REG_AUX_DAC;
	/** @brief Encoded I/O update rate register. */
	uint32_t REG_IOUP_RATE;
	/** @brief Upper 16 bits of the RAM segment 0 register. */
	uint16_t REG_RAMSEG0_1;
	/** @brief Lower 32 bits of the RAM segment 0 register. */
	uint32_t REG_RAMSEG0_0;
	/** @brief Upper 16 bits of the RAM segment 1 register. */
	uint16_t REG_RAMSEG1_1;
	/** @brief Lower 32 bits of the RAM segment 1 register. */
	uint32_t REG_RAMSEG1_0;
	/** @brief Encoded amplitude register. */
	uint32_t REG_AMP;
	/** @brief Encoded multichip synchronization register (unused). */
	uint32_t REG_MULTICHIP_SYNC;
	/** @brief Single-tone profile word 1: phase offset word and amplitude scale factor. */
	uint32_t REG_ST1;
	/** @brief Single-tone profile word 0: frequency tuning word. */
	uint32_t REG_ST0;
	/** @brief QDUC profile word 1: CCI factor, spectral invert, filter bypass, output scale, phase offset word. */
	uint32_t REG_QDUC1;
	/** @brief QDUC profile word 0: frequency tuning word (carrier frequency). */
	uint32_t REG_QDUC0;
	/** @brief Encoded RAM register (32-bit RAM word). */
	uint32_t REG_RAM;
} AD9957_REG;

/**
 * @brief Full AD9957 register image including all eight 64-bit profile registers.
 */
typedef struct AD9957_ChipData {
	/** @brief Encoded CFR1 configuration register. */
	uint32_t REG_CFR1;
	/** @brief Encoded CFR2 configuration register. */
	uint32_t REG_CFR2;
	/** @brief Encoded CFR3 configuration register. */
	uint32_t REG_CFR3;
	/** @brief Encoded auxiliary DAC register. */
	uint32_t REG_AUX_DAC;
	/** @brief Encoded I/O update rate register. */
	uint32_t REG_IOUP_RATE;
	/** @brief Upper 16 bits of the RAM segment 0 register. */
	uint16_t REG_RAMSEG0_1;
	/** @brief Lower 32 bits of the RAM segment 0 register. */
	uint32_t REG_RAMSEG0_0;
	/** @brief Upper 16 bits of the RAM segment 1 register. */
	uint16_t REG_RAMSEG1_1;
	/** @brief Lower 32 bits of the RAM segment 1 register. */
	uint32_t REG_RAMSEG1_0;
	/** @brief Encoded amplitude register. */
	uint32_t REG_AMP;
	/** @brief Encoded multichip synchronization register (unused). */
	uint32_t REG_MULTICHIP_SYNC;
	/** @brief Encoded profile 7 register (64-bit). */
	uint64_t REG_PROFILE7;
	/** @brief Encoded profile 6 register (64-bit). */
	uint64_t REG_PROFILE6;
	/** @brief Encoded profile 5 register (64-bit). */
	uint64_t REG_PROFILE5;
	/** @brief Encoded profile 4 register (64-bit). */
	uint64_t REG_PROFILE4;
	/** @brief Encoded profile 3 register (64-bit). */
	uint64_t REG_PROFILE3;
	/** @brief Encoded profile 2 register (64-bit). */
	uint64_t REG_PROFILE2;
	/** @brief Encoded profile 1 register (64-bit). */
	uint64_t REG_PROFILE1;
	/** @brief Encoded profile 0 register (64-bit). */
	uint64_t REG_PROFILE0;
	/** @brief Encoded RAM register (32-bit RAM word). */
	uint32_t REG_RAM;
} AD9957_INTREG;

/**
 * @brief Reset and configure the AD9957.
 *
 * Requires a 20 MHz reference and initializes all eight profiles. QDUC/IDAC use
 * a CCI interpolation factor of 2 and an output scale of 1. RAM playback and
 * FPGA streaming are not configured by this driver. Setup and register writes
 * require a running HAL tick for their delays; setup returns HAL_TIMEOUT if
 * PLL lock is not observed within 100 ms.
 *
 * @param refCLK Reference clock frequency in Hz (currently 20000000 only).
 * @param chip_mode One of AD_QDUC, AD_ST, AD_IDAC, or AD_OFF.
 * @param int_RAM_mode Must be AD_RAM_OFF; RAM playback is not implemented.
 * @return HAL status; HAL_TIMEOUT means PLL lock was not observed.
 */
HAL_StatusTypeDef AD9957_Setup(long refCLK, uint8_t chip_mode, uint8_t int_RAM_mode);

/**
 * @brief Check the AD9957 PLL lock input.
 * @return HAL_OK if PLL_LOCK is asserted, otherwise HAL_ERROR.
 */
HAL_StatusTypeDef AD9957_PLLCheck();

/**
 * @brief Calculate and store the frequency tuning word for a continuous-wave frequency.
 * @param frequency Requested output frequency in Hz.
 * @return HAL_ERROR for invalid input; otherwise the stored driver status.
 */
HAL_StatusTypeDef AD9957_CWFreq(int frequency);

/**
 * @brief Calculate and store the continuous-wave amplitude scale factor.
 * @param amplitude Output amplitude from 0.0 (off) to 1.0 (full scale).
 * @return HAL_ERROR for invalid input; otherwise the stored driver status.
 */
HAL_StatusTypeDef AD9957_CWAmplitude(float amplitude);

/**
 * @brief Calculate and store the single-tone phase offset word.
 * @param phase Phase offset in degrees in the range [0, 360).
 * @return HAL_ERROR for invalid input; otherwise the stored driver status.
 */
HAL_StatusTypeDef AD9957_CWPhase(float phase);

/**
 * @brief Fill the AD9957 internal RAM using an application-supplied buffer.
 *
 * Not implemented: the interface does not specify a word count or segment.
 *
 * @param databuffer Samples or configuration words to place in internal RAM.
 * @return HAL_ERROR because the required length and segment are unspecified.
 */
HAL_StatusTypeDef AD9957_FillIntRAM(int *databuffer);


#endif /* INC_AD9957_H_ */