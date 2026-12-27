/* SPDX-License-Identifier: GPL-2.0-or-later */
/* cc -Iinclude tests/reset_buffer.c src/tuner_*.c $(pkg-config --cflags --libs libusb-1.0) -lm -o reset_buffer && ./reset_buffer */
#include <assert.h>
#define libusb_control_transfer mock_control_transfer
#include "../src/librtlsdr.c"

static int results[2], writes;

int LIBUSB_CALL mock_control_transfer(libusb_device_handle *handle, uint8_t type,
		uint8_t request, uint16_t value, uint16_t index,
		unsigned char *data, uint16_t len, unsigned int timeout)
{
	assert(type == CTRL_OUT && value == USB_EPA_CTL);
	assert(index == ((USBB << 8) | 0x10) && len == 2);
	assert(writes < 2);
	assert(data[0] == (writes ? 0x00 : 0x10));
	assert(data[1] == (writes ? 0x00 : 0x02));
	return results[writes++];
}

static void check_reset(int stop, int start, int expected)
{
	rtlsdr_dev_t dev = { 0 };

	writes = 0;
	results[0] = stop;
	results[1] = start;
	assert(rtlsdr_reset_buffer(&dev) == expected);
	assert(writes == 2);
}

int main(void)
{
	assert(rtlsdr_reset_buffer(NULL) < 0 && writes == 0);
	check_reset(2, 2, 0);
	check_reset(LIBUSB_ERROR_PIPE, 2, LIBUSB_ERROR_PIPE);
	check_reset(2, LIBUSB_ERROR_TIMEOUT, LIBUSB_ERROR_TIMEOUT);
	check_reset(LIBUSB_ERROR_PIPE, LIBUSB_ERROR_TIMEOUT, LIBUSB_ERROR_PIPE);
	check_reset(1, 2, LIBUSB_ERROR_IO);
	check_reset(2, 0, LIBUSB_ERROR_IO);
	return 0;
}
