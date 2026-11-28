/* SPDX-License-Identifier: GPL-2.0-or-later */

#include <assert.h>
#include <libusb.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static struct libusb_device *devices[] = {(struct libusb_device *)1, NULL};
static struct libusb_transfer *pending[32];
static unsigned int pending_count;
static uint8_t replies[32][1024];
static int reply_lengths[32];
static unsigned int reply_get, reply_put;
static bool timeout_reply;
static unsigned int tap, instruction, ir, dr_bits = 1;
static bool asdp_active;
static uint64_t dr;
static const unsigned int next_tap[16][2] = {
	{1, 0}, {1, 2}, {3, 9}, {4, 5}, {4, 5}, {6, 8}, {6, 7}, {4, 8},
	{1, 2}, {10, 0}, {11, 12}, {11, 12}, {13, 15}, {13, 14}, {11, 15}, {1, 2},
};

static bool mode(const char *value)
{
	const char *selected = getenv("MOCK_DAP_USB_MODE");
	return selected && strcmp(selected, value) == 0;
}

static void record(const struct libusb_transfer *transfer)
{
	const char *path = getenv("MOCK_DAP_USB_LOG");
	assert(path);
	FILE *file = fopen(path, "a");
	assert(file);
	fprintf(file, "%c ", transfer->type == LIBUSB_TRANSFER_TYPE_CONTROL ? 'C' : 'B');
	int length = transfer->length;
	if (transfer->type == LIBUSB_TRANSFER_TYPE_CONTROL &&
			(transfer->buffer[0] & LIBUSB_ENDPOINT_IN))
		length = LIBUSB_CONTROL_SETUP_SIZE;
	else if (transfer->endpoint & LIBUSB_ENDPOINT_IN)
		length = 0;
	for (int i = 0; i < length; i++)
		fprintf(file, "%02x", transfer->buffer[i]);
	fputc('\n', file);
	fclose(file);
}

static unsigned int clock_tap(unsigned int tms, unsigned int tdi)
{
	unsigned int tdo = 0;
	if (tap == 11) {
		tdo = ir & 1;
		ir = (ir >> 1) | (tdi << 3);
	} else if (tap == 4) {
		tdo = dr & 1;
		dr = (dr >> 1) | ((uint64_t)tdi << (dr_bits - 1));
	}
	tap = next_tap[tap][tms];
	if (tap == 0) {
		ir = instruction = 0;
	} else if (tap == 15) {
		instruction = ir;
	} else if (tap == 3) {
		dr_bits = instruction == 9 ? 32 : 1;
		dr = instruction == 9 ? 0x1000063d : 0;
	}
	return tdo;
}

static void command(const uint8_t *data, unsigned int length)
{
	assert(length > 0 && length <= 64 && reply_put - reply_get < 32);
	unsigned int slot = reply_put++ % 32;
	uint8_t *response = replies[slot];
	memset(response, 0, sizeof(replies[slot]));
	response[0] = data[0];
	unsigned int size = 2;
	switch (data[0]) {
	case 0x00:
		assert(length == 2);
		switch (data[1]) {
		case 0xf0:
			response[1] = 1;
			response[2] = 3;
			size = 3;
			break;
		case 0xff:
			response[1] = 2;
			response[2] = 64;
			size = 4;
			break;
		case 0xfe:
			response[1] = 1;
			response[2] = 16;
			size = 3;
			break;
		case 0x03:
		case 0x04:
			response[1] = 5;
			memcpy(response + 2, "mock", 5);
			size = 7;
			break;
		}
		break;
	case 0x02:
		response[1] = data[1];
		break;
	case 0x10:
		response[1] = 0xff;
		break;
	case 0x14:
	case 0x84: {
		unsigned int input = 2, output = 2;
		for (unsigned int i = 0; i < data[1]; i++) {
			assert(input < length);
			uint8_t info = data[input++];
			unsigned int bits = info & 0x3f;
			if (!bits)
				bits = 64;
			unsigned int bytes = (bits + 7) / 8;
			assert(input + bytes <= length);
			for (unsigned int bit = 0; bit < bits; bit++) {
				unsigned int tdo = clock_tap((info >> 6) & 1,
						(data[input + bit / 8] >> (bit % 8)) & 1);
				if (info & 0x80)
					response[output + bit / 8] |= tdo << (bit % 8);
			}
			input += bytes;
			if (info & 0x80)
				output += bytes;
		}
		assert(input == length && output <= 64);
		size = output;
		break;
	}
	case 0x12:
	case 0x85: {
		unsigned int bits = data[1] ? data[1] : 256;
		assert(length == 2 + (bits + 7) / 8);
		for (unsigned int bit = 0; bit < bits; bit++)
			clock_tap((data[2 + bit / 8] >> (bit % 8)) & 1, 0);
		break;
	}
	case 0x9f:
		assert(length == 7 && memcmp(data + 1, "ASDP", 4) == 0 && data[6] == 0);
		response[2] = data[5];
		size = 20;
		if (data[5] == 0) {
			memcpy(response + 4, "ASDP\x01\x00\x00\x00\x80\x8d\x5b\x00\x83\x84\x85\x00", 16);
		} else if (data[5] == 1) {
			memcpy(response + 4, "EDMM\x01\x00\x00\x00\x86\x00\x0e\x00\x00\x00\x88\x13", 16);
		} else {
			response[1] = 6;
			size = 2;
		}
		break;
	case 0x83: {
		assert(length == 5);
		memcpy(response + 2, data + 1, 4);
		bool active = data[1] || data[2] || data[3] || data[4];
		if (active && !asdp_active)
			tap = ir = instruction = 0;
		asdp_active = active;
		size = 6;
		break;
	}
	case 0x7e:
		timeout_reply = true;
		break;
	case 0x7f:
		memcpy(response, data, length);
		size = length;
		break;
	default:
		assert(data[0] == 0x01 || data[0] == 0x03 || data[0] == 0x04 ||
				data[0] == 0x11 || data[0] == 0x13);
	}
	reply_lengths[slot] = size;
}

int libusb_init(libusb_context **ctx)
{
	*ctx = (libusb_context *)1;
	return 0;
}

void libusb_exit(libusb_context *ctx)
{
	(void)ctx;
}

ssize_t libusb_get_device_list(libusb_context *ctx, libusb_device ***list)
{
	(void)ctx;
	*list = devices;
	return 1;
}

void libusb_free_device_list(libusb_device **list, int unref_devices)
{
	(void)list;
	(void)unref_devices;
}

int libusb_get_device_descriptor(libusb_device *dev, struct libusb_device_descriptor *desc)
{
	(void)dev;
	memset(desc, 0, sizeof(*desc));
	desc->idVendor = 0x1209;
	desc->idProduct = 1;
	desc->iSerialNumber = 1;
	desc->iProduct = 2;
	desc->bMaxPacketSize0 = 8;
	desc->bNumConfigurations = 1;
	return 0;
}

int libusb_open(libusb_device *dev, libusb_device_handle **handle)
{
	(void)dev;
	*handle = (libusb_device_handle *)1;
	return 0;
}

void libusb_close(libusb_device_handle *handle)
{
	(void)handle;
}

int libusb_get_string_descriptor_ascii(libusb_device_handle *dev, uint8_t index,
		unsigned char *data, int length)
{
	(void)dev;
	const char *value = index == 1 ? "mock-probe" : "CMSIS-DAP mock";
	if (index == 3 && mode("unnamed"))
		value = "unrelated interface";
	unsigned int count = strlen(value);
	assert((int)count < length);
	memcpy(data, value, count + 1);
	return count;
}

int libusb_get_config_descriptor(libusb_device *dev, uint8_t index,
		struct libusb_config_descriptor **config)
{
	(void)dev;
	assert(index == 0);
	static const struct libusb_endpoint_descriptor endpoints[] = {
		{.bEndpointAddress = 0x01, .bmAttributes = 2, .wMaxPacketSize = 64},
		{.bEndpointAddress = 0x81, .bmAttributes = 2, .wMaxPacketSize = 64},
	};
	static struct libusb_interface_descriptor desc;
	desc = (struct libusb_interface_descriptor){
		.bInterfaceNumber = 3, .bInterfaceClass = 0xff, .iInterface = 3,
		.bInterfaceSubClass = 0x7c, .bInterfaceProtocol = 0xd0,
	};
	if (mode("wrong-protocol"))
		desc.bInterfaceProtocol = 0;
	if (mode("bulk")) {
		desc.bInterfaceSubClass = desc.bInterfaceProtocol = 0;
		desc.bNumEndpoints = 2;
		desc.endpoint = endpoints;
	}
	static struct libusb_interface interface;
	interface = (struct libusb_interface){.num_altsetting = 1, .altsetting = &desc};
	static struct libusb_config_descriptor configuration;
	configuration = (struct libusb_config_descriptor){
		.bNumInterfaces = 1, .bConfigurationValue = 1, .interface = &interface,
	};
	*config = &configuration;
	return 0;
}

void libusb_free_config_descriptor(struct libusb_config_descriptor *config)
{
	(void)config;
}

int libusb_get_configuration(libusb_device_handle *dev, int *config)
{
	(void)dev;
	*config = 1;
	return 0;
}

int libusb_claim_interface(libusb_device_handle *dev, int interface)
{
	(void)dev;
	assert(interface == 3);
	return mode("claim-failure") ? LIBUSB_ERROR_ACCESS : 0;
}

int libusb_release_interface(libusb_device_handle *dev, int interface)
{
	(void)dev;
	assert(interface == 3);
	return 0;
}

unsigned char *libusb_dev_mem_alloc(libusb_device_handle *dev, size_t length)
{
	(void)dev;
	(void)length;
	return NULL;
}

int libusb_submit_transfer(struct libusb_transfer *transfer)
{
	assert(pending_count < 32);
	assert(transfer->dev_handle == (libusb_device_handle *)1);
	assert(transfer->timeout > 0);
	record(transfer);
	pending[pending_count++] = transfer;
	return 0;
}

int libusb_handle_events_timeout_completed(libusb_context *ctx,
		struct timeval *timeout, int *completed)
{
	(void)ctx;
	(void)timeout;
	(void)completed;
	for (unsigned int i = 0; i < pending_count; i++) {
		struct libusb_transfer *transfer = pending[i];
		bool control = transfer->type == LIBUSB_TRANSFER_TYPE_CONTROL;
		uint8_t *data = transfer->buffer + (control ? LIBUSB_CONTROL_SETUP_SIZE : 0);
		bool input = transfer->endpoint & LIBUSB_ENDPOINT_IN;
		unsigned int length = transfer->length;
		if (control) {
			struct libusb_control_setup *setup = libusb_control_transfer_get_setup(transfer);
			input = setup->bmRequestType & LIBUSB_ENDPOINT_IN;
			assert(libusb_le16_to_cpu(setup->wIndex) == 3);
			assert(setup->bmRequestType == (input ? 0xa1 : 0x21));
			assert(setup->bRequest == (input ? 0x01 : 0x09));
			assert(libusb_le16_to_cpu(setup->wValue) == (input ? 0x0100 : 0x0200));
			length = libusb_le16_to_cpu(setup->wLength);
		}
		transfer->status = LIBUSB_TRANSFER_COMPLETED;
		transfer->actual_length = length;
		if (input) {
			if (reply_get == reply_put || timeout_reply) {
				transfer->status = LIBUSB_TRANSFER_TIMED_OUT;
				transfer->actual_length = 0;
				reply_get = reply_put;
				timeout_reply = false;
			} else {
				unsigned int slot = reply_get++ % 32;
				assert(length >= (unsigned int)reply_lengths[slot]);
				memcpy(data, replies[slot], reply_lengths[slot]);
				transfer->actual_length = reply_lengths[slot];
			}
		} else {
			command(data, length);
			if (data[0] == 0x7f && mode("short-write"))
				transfer->actual_length--;
		}
		transfer->callback(transfer);
	}
	pending_count = 0;
	return 0;
}
