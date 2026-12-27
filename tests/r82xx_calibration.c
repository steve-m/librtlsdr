/* SPDX-License-Identifier: GPL-2.0-or-later */
/* cc -Iinclude tests/r82xx_calibration.c src/tuner_r82xx.c -o calibration && ./calibration */
#include <assert.h>
#include <stdint.h>
#include <string.h>
#include "rtlsdr_i2c.h"
#include "tuner_r82xx.h"

static int polls, lock_on;

int rtlsdr_i2c_read_fn(void *dev, uint8_t addr, uint8_t *buf, int len)
{
	memset(buf, 0, len);
	if (len == 3 && ++polls == lock_on)
		buf[2] = 0x02; /* PLL lock bit, before bit reversal */
	if (len == 5)
		buf[4] = 0x80; /* valid filter calibration code */
	return len;
}

int rtlsdr_i2c_write_fn(void *dev, uint8_t addr, uint8_t *buf, int len)
{
	return len;
}

int rtlsdr_check_dongle_model(void *dev, char *manufact, char *product)
{
	return 0;
}

int rtlsdr_set_bias_tee_gpio(void *dev, int gpio, int on)
{
	return 0;
}

int main(void)
{
	struct r82xx_config cfg = { R820T_I2C_ADDR, 28800000, CHIP_R820T, 8, 0 };
	struct r82xx_priv good = { .cfg = &cfg }, bad = { .cfg = &cfg };

	lock_on = 2;
	assert(r82xx_init(&good) == 0);
	assert(polls == 2 && good.init_done && good.fil_cal_code == 1);

	polls = lock_on = 0;
	assert(r82xx_init(&bad) < 0);
	assert(polls == 2 && !bad.init_done);
	return 0;
}
