#include "ADF4355.h"
#include <assert.h>
#include <string.h>

extern ADF_CONF adf_config;
extern unsigned char setup_complete;

SPI_HandleTypeDef hspi2;
GPIO_TypeDef gpio_e;

static uint32_t writes[32];
static unsigned int write_count;
static int fail_at;

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state) {
	(void)port;
	(void)pin;
	(void)state;
}

GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin) {
	(void)port;
	(void)pin;
	return GPIO_PIN_SET;
}

void HAL_Delay(uint32_t milliseconds) {
	(void)milliseconds;
}

HAL_StatusTypeDef HAL_SPI_Transmit(SPI_HandleTypeDef *spi, uint8_t *data,
		uint16_t length, uint32_t timeout) {
	(void)spi;
	(void)timeout;
	assert(length == 4);
	uint32_t word = ((uint32_t)data[0] << 24)
			| ((uint32_t)data[1] << 16)
			| ((uint32_t)data[2] << 8)
			| (uint32_t)data[3];
	assert(write_count < 32);
	writes[write_count++] = word;
	return (int)(write_count - 1) == fail_at ? HAL_TIMEOUT : HAL_OK;
}

static void reset_mock(void) {
	memset(writes, 0, sizeof(writes));
	write_count = 0;
	fail_at = -1;
	setup_complete = 0;
}

static void test_setup(void) {
	reset_mock();
	assert(ADF4355_Setup(ADF_COLDSTART, 10000000, ADF_MODE_ACT, 200) == HAL_OK);
	assert(setup_complete == 1);
	assert(write_count == 13);
	assert(adf_config.REG5 == 0x00800025);
	assert(adf_config.REG8 == 0x102D0428);
	assert(adf_config.REG11 == 0x0061300B);
	assert((adf_config.REG12 & 0xFU) == 12);
	assert(adf_config.PFD == 10000000.0);

	reset_mock();
	assert(ADF4355_Setup(ADF_COLDSTART, 10000000, ADF_MODE_ACT, 200) == HAL_OK);
	assert(ADF4355_SetFrequency(56250000.0) == HAL_OK);
	assert(adf_config.RFDIV == 64);
	assert(adf_config.R6_RF_DIV_SEL == 6);
	assert(adf_config.R0_PRESCAL == 1);
}

static void test_validation_and_spi_errors(void) {
	reset_mock();
	assert(ADF4355_Setup(ADF_COLDSTART, 1000000, ADF_MODE_ACT, 200) == HAL_ERROR);
	assert(write_count == 0);

	reset_mock();
	assert(ADF4355_Setup(ADF_COLDSTART, 10000000, ADF_MODE_ACT, 200) == HAL_OK);
	fail_at = write_count + 2;
	HAL_StatusTypeDef status = ADF4355_SetFrequency(100000000.0);
	assert(status == HAL_TIMEOUT);
}

int main(void) {
	test_setup();
	test_validation_and_spi_errors();
	return 0;
}
