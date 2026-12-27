/* SPDX-License-Identifier: GPL-2.0-or-later */
/* cc -Iinclude tests/tuner_init.c src/tuner_*.c $(pkg-config --cflags --libs libusb-1.0) -lm -o tuner_init && ./tuner_init */
#include <assert.h>
#include <libusb.h>

/* Present a single RTL2832U and count cleanup calls on failed opens. */
static struct libusb_device_descriptor desc = { .idVendor = 0x0bda, .idProduct = 0x2832 };
static libusb_device *devices[] = { (libusb_device *)&desc, NULL };
static int releases, closes, exits;

#define libusb_init(ctx) (*(ctx) = (libusb_context *)&desc, 0)
#define libusb_get_device_list(ctx, list) (*(list) = devices, 1)
#define libusb_free_device_list(list, unref) ((void)0)
#define libusb_get_device_descriptor(dev, out) ((void)(dev), *(out) = desc, 0)
#define libusb_open(dev, handle) (*(handle) = (libusb_device_handle *)(dev), 0)
#define libusb_get_device(handle) devices[0]
#define libusb_get_string_descriptor_ascii(handle, index, data, len) ((void)0)
#define libusb_kernel_driver_active(handle, iface) 0
#define libusb_claim_interface(handle, iface) 0
#define libusb_release_interface(handle, iface) (++releases)
#define libusb_close(handle) (++closes)
#define libusb_exit(ctx) (++exits)

static int control(uint8_t type, uint16_t addr, uint16_t index, uint8_t *data, int len);
#define libusb_control_transfer(h, type, req, addr, index, data, len, timeout) \
	control(type, addr, index, data, len)
#include "../src/librtlsdr.c"

static int tuner, fail_reg, failed;

static int control(uint8_t type, uint16_t addr, uint16_t index, uint8_t *data, int len)
{
	if (type == CTRL_IN) {
		memset(data, 0, len);
		if (index != (IICB << 8) || addr != tuner)
			return len;
		if (len == 1)
			data[0] = tuner == R820T_I2C_ADDR ? R82XX_CHECK_VAL : FC2580_CHECK_VAL;
		if (len == 3)
			data[2] = 0x02; /* PLL locked */
		if (len == 5)
			data[4] = 0x80; /* valid calibration code */
	} else if (index == ((IICB << 8) | 0x10) && addr == tuner && len > 1) {
		/* Stop setup on failure and skip standby on an uninitialized R820T. */
		if (tuner == R820T_I2C_ADDR)
			assert(!failed);
		if (!failed && data[0] == fail_reg) {
			failed = 1;
			return LIBUSB_ERROR_PIPE;
		}
	}
	return len;
}

static void check_open(int addr, int reg, int expected)
{
	rtlsdr_dev_t *dev = NULL;

	tuner = addr;
	fail_reg = reg;
	failed = releases = closes = exits = 0;
	assert(rtlsdr_open(&dev, 0) == expected);
	if (expected) {
		assert(failed && dev == NULL);
	} else {
		assert(dev != NULL);
		assert(rtlsdr_close(dev) == 0);
	}
	assert(releases == 1 && closes == 1 && exits == 1);
}

int main(void)
{
	check_open(R820T_I2C_ADDR, -1, 0);
	check_open(FC2580_I2C_ADDR, 0x00, -EIO); /* positive FUNCTION_ERROR */
	check_open(R820T_I2C_ADDR, 0x05, LIBUSB_ERROR_PIPE); /* initial write */
	check_open(R820T_I2C_ADDR, 0x0d, LIBUSB_ERROR_PIPE); /* system setup */
	check_open(0, -1, 0); /* direct sampling without a tuner */
	return 0;
}
