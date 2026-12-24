#include "AD9957.h"
#include <assert.h>
#include <string.h>

/* Compile with a C11 compiler, adding tests and the parent directory to the
 * include path, and link this file together with AD9957.c. */
extern AD9957_CONF ad9957_config;
extern AD9957_REG reg;
HAL_StatusTypeDef AD9957_WriteRegister(uint8_t address);
HAL_StatusTypeDef AD9957_ReadRegister(uint32_t *target, uint8_t address);

SPI_HandleTypeDef hspi2;
GPIO_TypeDef gpio_e;

static uint8_t writes[32][9];
static uint16_t sizes[32];
static unsigned int write_count;
static int fail_at;
static HAL_StatusTypeDef receive_status;
static unsigned int lock_after;
static unsigned int lock_checks;
static GPIO_PinState ioup;
static unsigned int pulses;
static unsigned int pulse_delays;

static void reset_mock(void) {
	memset(writes, 0, sizeof(writes));
	memset(sizes, 0, sizeof(sizes));
	write_count = 0;
	fail_at = -1;
	receive_status = HAL_OK;
	lock_after = 0;
	lock_checks = 0;
	ioup = GPIO_PIN_RESET;
	pulses = 0;
	pulse_delays = 0;
}

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state) {
	(void)port;
	if (pin == AD9957_IOUP_Pin) {
		if (state == GPIO_PIN_SET) {
			assert(ioup == GPIO_PIN_RESET);
			++pulses;
		} else if (ioup == GPIO_PIN_SET) {
			assert(pulse_delays == pulses);
		}
		ioup = state;
	}
}

GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin) {
	(void)port;
	assert(pin == AD9957_PLL_LOCK_Pin);
	return lock_checks++ >= lock_after ? GPIO_PIN_SET : GPIO_PIN_RESET;
}

void HAL_Delay(uint32_t milliseconds) {
	assert(milliseconds > 0);
	if (ioup == GPIO_PIN_SET) {
		++pulse_delays;
	}
}

HAL_StatusTypeDef HAL_SPI_Transmit(SPI_HandleTypeDef *spi, uint8_t *data,
		uint16_t length, uint32_t timeout) {
	(void)spi;
	(void)timeout;
	assert(write_count < 32 && length <= 9);
	memcpy(writes[write_count], data, length);
	sizes[write_count] = length;
	return (int)write_count++ == fail_at ? HAL_TIMEOUT : HAL_OK;
}

HAL_StatusTypeDef HAL_SPI_Receive(SPI_HandleTypeDef *spi, uint8_t *data,
		uint16_t length, uint32_t timeout) {
	(void)spi;
	(void)timeout;
	assert(length == 4);
	data[0] = 0x12; data[1] = 0x34; data[2] = 0xAB; data[3] = 0xCD;
	return receive_status;
}

static void test_setup(void) {
	static const uint8_t st_profile[] = {
		0x0E, 0x39, 0x98, 0x40, 0x00, 0x0C, 0xCC, 0xCC, 0xCC
	};
	static const uint8_t qduc_profile[] = {
		0x0E, 0x08, 0x80, 0x00, 0x00, 0x0C, 0xCC, 0xCC, 0xCC
	};
	static const uint8_t cfr2[] = {CFR2, 0x01, 0x40, 0x08, 0x20};
	static const uint8_t cfr3[] = {CFR3, 0x1D, 0x1F, 0x41, 0x64};
	reset_mock();
	lock_after = 3;
	assert(AD9957_Setup(20000000, AD_ST, AD_RAM_OFF) == HAL_OK);
	assert(lock_checks == 4 && write_count == 21 && pulses == 21);
	assert(sizes[6] == sizeof(st_profile));
	assert(memcmp(writes[6], st_profile, sizeof(st_profile)) == 0);
	assert(memcmp(writes[1], cfr2, sizeof(cfr2)) == 0);
	assert(memcmp(writes[2], cfr3, sizeof(cfr3)) == 0);
	for (unsigned int i = 0; i < 8; ++i) {
		assert(writes[6 + 2 * i][0] == PROFILE_0 + i);
	}
	assert(writes[0][1] == 0x01 && writes[0][4] == 0x02);

	reset_mock();
	assert(AD9957_Setup(20000000, AD_QDUC, AD_RAM_OFF) == HAL_OK);
	assert(memcmp(writes[6], qduc_profile, sizeof(qduc_profile)) == 0);
	assert(writes[1][1] == 0x00); /* No stale single-tone ASF setting. */

	reset_mock();
	assert(AD9957_Setup(20000000, AD_IDAC, AD_RAM_OFF) == HAL_OK);
	assert(memcmp(writes[6], qduc_profile, sizeof(qduc_profile)) == 0);
	assert(writes[0][1] == 0x02);

	reset_mock();
	assert(AD9957_Setup(20000000, AD_OFF, AD_RAM_OFF) == HAL_OK);
	assert(writes[0][1] == 0x01 && writes[0][4] == 0x42);
}

static void test_failures(void) {
	reset_mock();
	assert(AD9957_Setup(10000000, AD_ST, AD_RAM_OFF) == HAL_ERROR);
	assert(AD9957_Setup(20000000, AD_QDUC, AD_RAM_QDUC) == HAL_ERROR);
	assert(AD9957_Setup(20000000, 0x80, AD_RAM_OFF) == HAL_ERROR);
	assert(AD9957_FillIntRAM(0) == HAL_ERROR);
	assert(write_count == 0);

	reset_mock();
	fail_at = 2;
	assert(AD9957_Setup(20000000, AD_ST, AD_RAM_OFF) == HAL_TIMEOUT);
	assert(write_count == 3 && pulses == 2 && ioup == GPIO_PIN_RESET);

	reset_mock();
	fail_at = 6;
	assert(AD9957_Setup(20000000, AD_ST, AD_RAM_OFF) == HAL_TIMEOUT);
	assert(write_count == 7 && pulses == 6);

	reset_mock();
	lock_after = 100;
	assert(AD9957_Setup(20000000, AD_ST, AD_RAM_OFF) == HAL_TIMEOUT);
	assert(lock_checks == 100);
}

static void test_register_access(void) {
	static const uint8_t segment[] = {RAMSEG0, 0x12, 0x34, 0x89, 0xAB, 0xCD, 0xEF};
	uint32_t value = 0;
	reset_mock();
	reg.REG_RAMSEG0_1 = 0x1234;
	reg.REG_RAMSEG0_0 = 0x89ABCDEF;
	assert(AD9957_WriteRegister(RAMSEG0) == HAL_OK);
	assert(sizes[0] == sizeof(segment));
	assert(memcmp(writes[0], segment, sizeof(segment)) == 0);
	assert(AD9957_ReadRegister(&value, CFR1) == HAL_OK);
	assert(value == 0x1234ABCD);
	receive_status = HAL_ERROR;
	value = 0xFEEDFACE;
	assert(AD9957_ReadRegister(&value, CFR1) == HAL_ERROR);
	assert(value == 0xFEEDFACE);
	assert(AD9957_ReadRegister(&value, PROFILE_0) == HAL_ERROR);
	reset_mock();
	fail_at = 0;
	assert(AD9957_ReadRegister(&value, CFR1) == HAL_TIMEOUT);
	assert(value == 0xFEEDFACE);
}

int main(void) {
	test_setup();
	test_failures();
	test_register_access();
	return 0;
}
