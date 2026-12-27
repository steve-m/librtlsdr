/* SPDX-License-Identifier: GPL-2.0-or-later */
/* cc -Iinclude tests/r82xx_retune.c src/tuner_*.c $(pkg-config --cflags --libs libusb-1.0) -lm -o r82xx_retune && ./r82xx_retune */
#include <assert.h>
#define libusb_control_transfer mock_control_transfer
#include "../src/librtlsdr.c"

static int polls, lock_on = 1;

int LIBUSB_CALL mock_control_transfer(libusb_device_handle *handle, uint8_t type,
		uint8_t request, uint16_t value, uint16_t index,
		unsigned char *data, uint16_t len, unsigned int timeout)
{
	if (type == CTRL_IN) {
		memset(data, 0, len);
		if (index != (IICB << 8))
			return len;
		if (len == 5)
			data[4] = 0x80; /* valid filter calibration code */
		if (len == 3 && ++polls == lock_on)
			data[2] = 0x02; /* PLL lock bit, before bit reversal */
	}
	return len;
}

int main(void)
{
	rtlsdr_dev_t dev = { 0 };

	dev.tuner_type = RTLSDR_TUNER_R820T;
	dev.tuner = &tuners[dev.tuner_type];
	dev.tun_xtal = DEF_RTL_XTAL_FREQ;
	assert(dev.tuner->init(&dev) == 0);

	polls = 0;
	assert(rtlsdr_set_center_freq(&dev, 100000000) == 0);
	assert(rtlsdr_get_center_freq(&dev) == 100000000);

	polls = lock_on = 0;
	assert(rtlsdr_set_center_freq(&dev, 101000000) < 0);
	assert(polls == 2 && rtlsdr_get_center_freq(&dev) == 0);

	polls = 0;
	lock_on = 2;
	assert(rtlsdr_set_center_freq(&dev, 101000000) == 0);
	assert(rtlsdr_get_center_freq(&dev) == 101000000);
	return 0;
}
