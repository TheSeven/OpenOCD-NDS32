// SPDX-License-Identifier: GPL-2.0-or-later

/***************************************************************************
 *   Copyright (C) 2021 by Adrian Negreanu                                 *
 *   groleo@gmail.com                                                      *
 *                                                                         *
 *   Copyright (C) 2018 by Mickaël Thomas                                  *
 *   mickael9@gmail.com                                                    *
 *                                                                         *
 *   Copyright (C) 2016 by Maksym Hilliaka                                 *
 *   oter@frozen-team.com                                                  *
 *                                                                         *
 *   Copyright (C) 2016 by Phillip Pearson                                 *
 *   pp@myelin.co.nz                                                       *
 *                                                                         *
 *   Copyright (C) 2014 by Paul Fertser                                    *
 *   fercerpav@gmail.com                                                   *
 *                                                                         *
 *   Copyright (C) 2013 by mike brown                                      *
 *   mike@theshedworks.org.uk                                              *
 *                                                                         *
 *   Copyright (C) 2013 by Spencer Oliver                                  *
 *   spen@spen-soft.co.uk                                                  *
 ***************************************************************************/

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include <transport/transport.h>
#include "helper/replacements.h"
#include <jtag/adapter.h>
#include <jtag/swd.h>
#include <jtag/interface.h>
#include <jtag/commands.h>
#include <jtag/tcl.h>
#include <target/cortex_m.h>
#include <target/nds32_edm.h>

#include "cmsis_dap.h"

#define TIMEOUT_MS	6000

/* Create a dummy backend for 'backend' command if real one does not build */
#if BUILD_CMSIS_DAP_USB == 0
const struct cmsis_dap_backend cmsis_dap_usb_backend = {
	.name = "usb_bulk",
};
const struct cmsis_dap_backend cmsis_dap_usb_control_backend = {
	.name = "usb_control",
};
#endif

#if BUILD_CMSIS_DAP_HID == 0
const struct cmsis_dap_backend cmsis_dap_hid_backend = {
	.name = "hid"
};
#endif

#if BUILD_CMSIS_DAP_TCP == 0
const struct cmsis_dap_backend cmsis_dap_tcp_backend = {
	.name = "tcp"
};
#endif

static const struct cmsis_dap_backend *const cmsis_dap_backends[] = {
	&cmsis_dap_usb_backend,
	&cmsis_dap_usb_control_backend,
	&cmsis_dap_hid_backend,
	&cmsis_dap_tcp_backend,
};

/* USB Config */

/* Known vid/pid pairs:
 * VID 0xc251: Keil Software
 * PID 0xf001: LPC-Link-II CMSIS_DAP
 * PID 0xf002: OPEN-SDA CMSIS_DAP (Freedom Board)
 * PID 0x2722: Keil ULINK2 CMSIS-DAP
 * PID 0x2750: Keil ULINKplus CMSIS-DAP
 *
 * VID 0x0d28: mbed Software
 * PID 0x0204: MBED CMSIS-DAP
 */

static int cmsis_dap_backend = -1;
static bool swd_mode;
static bool cmsis_dap_quirk_mode;  /* enable expensive workarounds */
static bool andes_sdp;
static bool asdp_identified;
static bool asdp_connected;
static uint32_t asdp_max_hz;
static uint32_t asdp_actual_hz;
static uint8_t asdp_clock_id;
static uint8_t asdp_jtag_id;
static uint8_t asdp_tms_id;
static uint8_t asdp_memory_id;
static uint8_t asdp_edmx_id;
static uint16_t asdp_max_read_words;
static uint16_t asdp_max_write_words;
static uint16_t asdp_memory_timeout_ms;
static uint8_t asdp_edmx_max_operations;
static uint8_t asdp_edmx_max_repeat;
static uint16_t asdp_edmx_timeout_ms;
static uint16_t asdp_next_tag;
static bool asdp_transport_error;

#define CMD_ASDP_INFO           0x9f
#define ASDP_TYPE_BASE          0x50445341
#define ASDP_TYPE_MEMORY        0x4d4d4445
#define ASDP_TYPE_EDMX          0x584d4445

/* CMSIS-DAP General Commands */
#define CMD_DAP_INFO              0x00
#define CMD_DAP_LED               0x01
#define CMD_DAP_CONNECT           0x02
#define CMD_DAP_DISCONNECT        0x03
#define CMD_DAP_WRITE_ABORT       0x08
#define CMD_DAP_DELAY             0x09
#define CMD_DAP_RESET_TARGET      0x0A

/* CMD_INFO */
#define INFO_ID_VENDOR            0x01      /* string */
#define INFO_ID_PRODUCT           0x02      /* string */
#define INFO_ID_SERNUM            0x03      /* string */
#define INFO_ID_FW_VER            0x04      /* string */
#define INFO_ID_TD_VEND           0x05      /* string */
#define INFO_ID_TD_NAME           0x06      /* string */
#define INFO_ID_CAPS              0xf0      /* byte */
#define INFO_ID_PKT_CNT           0xfe      /* byte */
#define INFO_ID_PKT_SZ            0xff      /* short */
#define INFO_ID_SWO_BUF_SZ        0xfd      /* word */

#define INFO_CAPS_SWD                 BIT(0)
#define INFO_CAPS_JTAG                BIT(1)
#define INFO_CAPS_SWO_UART            BIT(2)
#define INFO_CAPS_SWO_MANCHESTER      BIT(3)
#define INFO_CAPS_ATOMIC_CMDS         BIT(4)
#define INFO_CAPS_TEST_DOMAIN_TIMER   BIT(5)
#define INFO_CAPS_SWO_STREAMING_TRACE BIT(6)
#define INFO_CAPS_UART_PORT           BIT(7)
#define INFO_CAPS_USB_COM_PORT        BIT(8)
#define INFO_CAPS__NUM_CAPS               9

/* CMD_LED */
#define LED_ID_CONNECT            0x00
#define LED_ID_RUN                0x01

#define LED_OFF                   0x00
#define LED_ON                    0x01

/* CMD_CONNECT */
#define CONNECT_DEFAULT           0x00
#define CONNECT_SWD               0x01
#define CONNECT_JTAG              0x02

/* CMSIS-DAP Common SWD/JTAG Commands */
#define CMD_DAP_DELAY             0x09
#define CMD_DAP_SWJ_PINS          0x10
#define CMD_DAP_SWJ_CLOCK         0x11
#define CMD_DAP_SWJ_SEQ           0x12

/*
 * PINS
 * Bit 0: SWCLK/TCK
 * Bit 1: SWDIO/TMS
 * Bit 2: TDI
 * Bit 3: TDO
 * Bit 5: nTRST
 * Bit 7: nRESET
 */

#define SWJ_PIN_TCK               (1<<0)
#define SWJ_PIN_TMS               (1<<1)
#define SWJ_PIN_TDI               (1<<2)
#define SWJ_PIN_TDO               (1<<3)
#define SWJ_PIN_TRST              (1<<5)
#define SWJ_PIN_SRST              (1<<7)

/* CMSIS-DAP SWD Commands */
#define CMD_DAP_SWD_CONFIGURE     0x13
#define CMD_DAP_SWD_SEQUENCE      0x1D

/* CMSIS-DAP JTAG Commands */
#define CMD_DAP_JTAG_SEQ          0x14
#define CMD_DAP_JTAG_CONFIGURE    0x15
#define CMD_DAP_JTAG_IDCODE       0x16

/* CMSIS-DAP JTAG sequence info masks */
/* Number of bits to clock through (0 means 64) */
#define DAP_JTAG_SEQ_TCK          0x3F
/* TMS will be set during the sequence if this bit is set */
#define DAP_JTAG_SEQ_TMS          0x40
/* TDO output will be captured if this bit is set */
#define DAP_JTAG_SEQ_TDO          0x80


/* CMSIS-DAP Transfer Commands */
#define CMD_DAP_TFER_CONFIGURE    0x04
#define CMD_DAP_TFER              0x05
#define CMD_DAP_TFER_BLOCK        0x06
#define CMD_DAP_TFER_ABORT        0x07

/* DAP_TransferBlock increases the sum of command/response sizes
 * (due to 16-bit Transfer Count) if used in a small packet.
 * Prevent using it until we have at least r/w operations. */
#define CMD_DAP_TFER_BLOCK_MIN_OPS 4

/* DAP Status Code */
#define DAP_OK                    0
#define DAP_ERROR                 0xFF

/* CMSIS-DAP SWO Commands */
#define CMD_DAP_SWO_TRANSPORT     0x17
#define CMD_DAP_SWO_MODE          0x18
#define CMD_DAP_SWO_BAUDRATE      0x19
#define CMD_DAP_SWO_CONTROL       0x1A
#define CMD_DAP_SWO_STATUS        0x1B
#define CMD_DAP_SWO_DATA          0x1C
#define CMD_DAP_SWO_EX_STATUS     0x1E

/* SWO transport mode for reading trace data */
#define DAP_SWO_TRANSPORT_NONE    0
#define DAP_SWO_TRANSPORT_DATA    1
#define DAP_SWO_TRANSPORT_WINUSB  2

/* SWO trace capture mode */
#define DAP_SWO_MODE_OFF          0
#define DAP_SWO_MODE_UART         1
#define DAP_SWO_MODE_MANCHESTER   2

/* SWO trace data capture */
#define DAP_SWO_CONTROL_STOP      0
#define DAP_SWO_CONTROL_START     1

/* SWO trace status */
#define DAP_SWO_STATUS_CAPTURE_INACTIVE      0
#define DAP_SWO_STATUS_CAPTURE_ACTIVE        1
#define DAP_SWO_STATUS_CAPTURE_MASK          BIT(0)
#define DAP_SWO_STATUS_STREAM_ERROR_MASK     BIT(6)
#define DAP_SWO_STATUS_BUFFER_OVERRUN_MASK   BIT(7)

/* CMSIS-DAP Vendor Commands
 * None as yet... */

static const char * const info_caps_str[INFO_CAPS__NUM_CAPS] = {
	"SWD supported",
	"JTAG supported",
	"SWO-UART supported",
	"SWO-MANCHESTER supported",
	"Atomic commands supported",
	"Test domain timer supported",
	"SWO streaming trace supported",
	"UART communication port supported",
	"UART via USB COM port supported",
};

struct pending_scan_result {
	/** Offset in bytes in the CMD_DAP_JTAG_SEQ response buffer. */
	unsigned int first;
	/** Number of bits to read. */
	unsigned int length;
	/** Location to store the result */
	uint8_t *buffer;
	/** Offset in the destination buffer */
	unsigned int buffer_offset;
};

/* Each block in FIFO can contain up to pending_queue_len transfers */
static unsigned int pending_queue_len;
static unsigned int tfer_max_command_size;
static unsigned int tfer_max_response_size;

/* pointers to buffers that will receive jtag scan results on the next flush */
#define MAX_PENDING_SCAN_RESULTS 256
static int pending_scan_result_count;
static struct pending_scan_result pending_scan_results[MAX_PENDING_SCAN_RESULTS];

/* queued JTAG sequences that will be executed on the next flush */
#define QUEUED_SEQ_BUF_LEN (cmsis_dap_handle->packet_usable_size - 3)
static int queued_seq_count;
static int queued_seq_buf_end;
static int queued_seq_tdo_ptr;
static unsigned int queued_logical_clocks;
static uint8_t queued_seq_buf[1024]; /* TODO: make dynamic / move into cmsis object */

static int queued_retval;

static uint8_t output_pins = SWJ_PIN_SRST | SWJ_PIN_TRST;

static struct cmsis_dap *cmsis_dap_handle;


static int cmsis_dap_quit(void);
static int cmsis_dap_flush(void);

static int cmsis_dap_open(void)
{
	const struct cmsis_dap_backend *backend = NULL;

	struct cmsis_dap *dap = calloc(1, sizeof(struct cmsis_dap));
	if (!dap) {
		LOG_ERROR("unable to allocate memory");
		return ERROR_FAIL;
	}

	int retval = ERROR_FAIL;
	if (cmsis_dap_backend >= 0) {
		/* Use forced backend */
		backend = cmsis_dap_backends[cmsis_dap_backend];
		if (backend->open)
			retval = backend->open(dap, adapter_usb_get_vids(),
				adapter_usb_get_pids(), adapter_get_required_serial());
		else
			LOG_ERROR("Requested CMSIS-DAP backend is disabled by configure");

	} else {
		/* Try all backends */
		for (unsigned int i = 0; i < ARRAY_SIZE(cmsis_dap_backends); i++) {
			backend = cmsis_dap_backends[i];
			if (!backend->open)
				continue;

			retval = backend->open(dap, adapter_usb_get_vids(), adapter_usb_get_pids(), adapter_get_required_serial());
			if (retval == ERROR_OK)
				break;
		}
	}

	if (retval != ERROR_OK) {
		LOG_ERROR("unable to find a matching CMSIS-DAP device");
		free(dap);
		return retval;
	}

	dap->backend = backend;

	cmsis_dap_handle = dap;

	return ERROR_OK;
}

static void cmsis_dap_close(struct cmsis_dap *dap)
{
	if (dap->backend) {
		if (dap->backend->close)
			dap->backend->close(dap);
		dap->backend = NULL;
	}

	free(dap->packet_buffer);

	for (unsigned int i = 0; i < MAX_PENDING_REQUESTS; i++) {
		free(dap->pending_fifo[i].transfers);
		dap->pending_fifo[i].transfers = NULL;
	}

	free(cmsis_dap_handle);
	cmsis_dap_handle = NULL;
}

static void cmsis_dap_flush_read(struct cmsis_dap *dap)
{
	unsigned int i;
	/* Some CMSIS-DAP adapters keep buffered packets over
	 * USB close/open so we need to flush up to 64 old packets
	 * to be sure all buffers are empty */
	for (i = 0; i < 64; i++) {
		int retval = dap->backend->read(dap, CMSIS_DAP_TIMEOUT_SHORT_MS,
				CMSIS_DAP_BLOCKING);
		if (retval == ERROR_TIMEOUT_REACHED)
			break;
	}
	if (i)
		LOG_DEBUG("Flushed %u packets", i);
}

/* Send a message and receive the reply */
static int cmsis_dap_xfer_timeout(struct cmsis_dap *dap, int txlen,
						  unsigned int min_resp_size, int timeout_ms)
{
	if (dap->write_count + dap->read_count) {
		LOG_ERROR("internal: queue not empty before xfer");
	}
	if (dap->pending_fifo_block_count) {
		LOG_ERROR("pending %u blocks, flushing", dap->pending_fifo_block_count);
		while (dap->pending_fifo_block_count) {
			dap->backend->read(dap, CMSIS_DAP_TIMEOUT_SHORT_MS,
					CMSIS_DAP_BLOCKING);
			dap->pending_fifo_block_count--;
		}
		dap->pending_fifo_put_idx = 0;
		dap->pending_fifo_get_idx = 0;
	}

	uint8_t current_cmd = dap->command[0];
	int retval = dap->backend->write(dap, txlen, timeout_ms);
	if (retval < 0)
		return retval;

	/* get reply */
	retval = dap->backend->read(dap, timeout_ms, CMSIS_DAP_BLOCKING);
	if (retval < 0)
		return retval;

	uint8_t *resp = dap->response;
	unsigned int resp_size = retval;
	if (resp_size >= 1) {
		if (resp[0] == DAP_ERROR) {
			LOG_ERROR("CMSIS-DAP command 0x%" PRIx8 " not implemented", current_cmd);
			return ERROR_NOT_IMPLEMENTED;
		}

		if (resp[0] != current_cmd) {
			LOG_ERROR("CMSIS-DAP command mismatch. Sent 0x%" PRIx8
				 " received 0x%" PRIx8, current_cmd, resp[0]);

			dap->backend->cancel_all(dap);
			cmsis_dap_flush_read(dap);
			return ERROR_FAIL;
		}
	}

	if (resp_size < min_resp_size) {
		LOG_ERROR("CMSIS-DAP command 0x%" PRIx8
				  " response too short (expected %u got %u)",
				  current_cmd, min_resp_size, retval);
		return ERROR_JTAG_DEVICE_ERROR;
	}
	dap->response_size = resp_size;

	return ERROR_OK;
}

static int cmsis_dap_xfer(struct cmsis_dap *dap, int txlen,
		unsigned int min_resp_size)
{
	return cmsis_dap_xfer_timeout(dap, txlen, min_resp_size, TIMEOUT_MS);
}

static int cmsis_dap_asdp_xfer(int txlen, unsigned int response_size,
		unsigned int clocks)
{
	struct cmsis_dap *dap = cmsis_dap_handle;
	unsigned int timeout_ms = TIMEOUT_MS;
	if (dap->command[0] == asdp_clock_id && !asdp_connected &&
			le_to_h_u32(dap->command + 1))
		timeout_ms += 16001; /* Recovery may take 16 cycles at only 1 Hz. */
	else if (clocks && asdp_actual_hz)
		timeout_ms += DIV_ROUND_UP((uint64_t)3000 * clocks, asdp_actual_hz);

	int retval = cmsis_dap_xfer_timeout(dap, txlen, 2, timeout_ms);
	if (retval == ERROR_OK && dap->response[1] != 0) {
		LOG_ERROR("ASDP command 0x%02x failed with status 0x%02x",
			dap->command[0], dap->response[1]);
		retval = ERROR_JTAG_DEVICE_ERROR;
	}
	if (retval == ERROR_OK && dap->response_size < response_size) {
		LOG_ERROR("ASDP response too short: expected %u, got %u",
			response_size, dap->response_size);
		retval = ERROR_JTAG_DEVICE_ERROR;
	}
	if (retval != ERROR_OK) {
		asdp_connected = false;
		LOG_ERROR("ASDP transaction failed; reinitialize the adapter before further scans");
	}
	return retval;
}

static int cmsis_dap_asdp_rate(int khz)
{
	if (asdp_transport_error) {
		LOG_ERROR("ASDP transport is unusable; reopen the adapter before reconnecting");
		return ERROR_JTAG_DEVICE_ERROR;
	}
	if (khz < 0 || (uint64_t)khz * 1000 > UINT32_MAX) {
		LOG_ERROR("ASDP requires a clock representable in 32-bit Hz");
		return ERROR_COMMAND_ARGUMENT_INVALID;
	}
	uint32_t requested = (uint32_t)khz * 1000;
	uint8_t *command = cmsis_dap_handle->command;
	command[0] = asdp_clock_id;
	h_u32_to_le(command + 1, requested);
	bool recovery = !asdp_connected && requested;
	int retval = cmsis_dap_asdp_xfer(5, 6, 0);
	if (retval != ERROR_OK)
		return retval;

	uint32_t actual = le_to_h_u32(cmsis_dap_handle->response + 2);
	if ((requested && !actual) || actual > MIN(requested, asdp_max_hz)) {
		LOG_ERROR("ASDP returned invalid clock %" PRIu32 " Hz (requested %" PRIu32
			", maximum %" PRIu32 ")", actual, requested, asdp_max_hz);
		asdp_connected = false;
		return ERROR_JTAG_DEVICE_ERROR;
	}
	asdp_actual_hz = actual;
	asdp_connected = requested != 0;
	if (recovery) {
		tap_set_state(TAP_RESET);
		tap_set_end_state(TAP_RESET);
	}
	LOG_INFO("ASDP physical clock: %" PRIu32 " Hz (requested %" PRIu32 " Hz)",
		actual, requested);
	return ERROR_OK;
}

static int cmsis_dap_asdp_discover(void)
{
	struct cmsis_dap *dap = cmsis_dap_handle;
	bool ids[32] = {0};
	ids[CMD_ASDP_INFO - 0x80] = true;
	bool memory_seen = false;
	bool edmx_seen = false;
	asdp_max_read_words = 0;
	asdp_max_write_words = 0;
	asdp_memory_id = 0;
	asdp_edmx_id = 0;
	asdp_edmx_max_operations = 0;
	asdp_edmx_max_repeat = 0;
	asdp_edmx_timeout_ms = 0;
	for (unsigned int index = 0; index <= UINT8_MAX; index++) {
		memcpy(dap->command, "\x9f" "ASDP", 5);
		dap->command[5] = index;
		dap->command[6] = 0;
		int retval = cmsis_dap_xfer(dap, 7, 2);
		if (retval != ERROR_OK)
			return retval;
		uint8_t *response = dap->response;
		if (response[1] == 6 && index)
			break;
		if (response[1] || dap->response_size < 12 || response[2] != index ||
				response[3] || response[11]) {
			LOG_ERROR("Invalid ASDP extension descriptor at index %u", index);
			return ERROR_JTAG_DEVICE_ERROR;
		}
		uint32_t type = le_to_h_u32(response + 4);
		if (!index && (type != ASDP_TYPE_BASE || response[8] != 1 || response[9])) {
			LOG_ERROR("Incompatible ASDP base descriptor");
			return ERROR_JTAG_DEVICE_ERROR;
		}
		if (index && type == ASDP_TYPE_BASE) {
			LOG_ERROR("Duplicate ASDP base descriptor");
			return ERROR_JTAG_DEVICE_ERROR;
		}
		if ((type != ASDP_TYPE_BASE && type != ASDP_TYPE_MEMORY &&
				type != ASDP_TYPE_EDMX) ||
				response[8] != 1 || response[9])
			continue;
		if (dap->response_size < 20 || response[10]) {
			LOG_ERROR("Invalid ASDP descriptor layout at index %u", index);
			return ERROR_JTAG_DEVICE_ERROR;
		}
		unsigned int first = type == ASDP_TYPE_BASE ? 16 : 12;
		unsigned int count = type == ASDP_TYPE_BASE ? 3 : 1;
		for (unsigned int i = first; i < first + count; i++) {
			uint8_t id = response[i];
			if (id < 0x80 || id >= CMD_ASDP_INFO || ids[id - 0x80]) {
				LOG_ERROR("Invalid or duplicate ASDP operation ID 0x%02x", id);
				return ERROR_JTAG_DEVICE_ERROR;
			}
			ids[id - 0x80] = true;
		}
		if (type == ASDP_TYPE_BASE) {
			asdp_max_hz = le_to_h_u32(response + 12);
			if (!asdp_max_hz || response[19]) {
				LOG_ERROR("Invalid ASDP base clock or reserved field");
				return ERROR_JTAG_DEVICE_ERROR;
			}
			asdp_clock_id = response[16];
			asdp_jtag_id = response[17];
			asdp_tms_id = response[18];
			asdp_identified = true;
		} else if (type == ASDP_TYPE_MEMORY) {
			uint16_t reads = le_to_h_u16(response + 14);
			uint16_t writes = le_to_h_u16(response + 16);
			uint16_t timeout = le_to_h_u16(response + 18);
			if (memory_seen || response[13] || (!reads && !writes) ||
					reads > (dap->packet_usable_size - 8) / 4 ||
					writes > (dap->packet_usable_size - 14) / 4 ||
					!timeout || timeout > 5000) {
				LOG_ERROR("Invalid ASDP memory descriptor");
				return ERROR_JTAG_DEVICE_ERROR;
			}
			memory_seen = true;
			asdp_memory_id = response[12];
			asdp_max_read_words = reads;
			asdp_max_write_words = writes;
			asdp_memory_timeout_ms = timeout;
		} else {
			uint8_t max_operations = response[14];
			uint8_t max_repeat = response[15];
			uint16_t timeout = le_to_h_u16(response + 16);
			if (edmx_seen || response[13] || !max_operations || !max_repeat ||
					max_repeat > (dap->packet_usable_size - 12) / 4 ||
					!timeout || timeout > 5000 ||
					response[18] || response[19]) {
				LOG_ERROR("Invalid ASDP EDMX descriptor");
				return ERROR_JTAG_DEVICE_ERROR;
			}
			edmx_seen = true;
			asdp_edmx_id = response[12];
			asdp_edmx_max_operations = max_operations;
			asdp_edmx_max_repeat = max_repeat;
			asdp_edmx_timeout_ms = timeout;
		}
	}
	return ERROR_OK;
}

static int cmsis_dap_asdp_connect(void)
{
	int retval = cmsis_dap_asdp_discover();
	if (retval != ERROR_OK)
		return retval;
	retval = cmsis_dap_asdp_rate(adapter_get_speed_khz());
	if (retval != ERROR_OK)
		return retval;
	if (!asdp_connected) {
		LOG_ERROR("ASDP initialization requires a nonzero debug clock");
		return ERROR_JTAG_DEVICE_ERROR;
	}
	tap_set_state(TAP_RESET);
	tap_set_end_state(TAP_RESET);
	LOG_INFO("CMSIS-DAP: Interface Initialised (Andes SDP, ASDP v1.0)");
	return ERROR_OK;
}

static int cmsis_dap_asdp_transfer_memory(struct jtag_tap *tap, uint32_t address,
		uint32_t count, uint32_t *read_words, const uint32_t *write_words, uint32_t *completed)
{
	struct cmsis_dap *dap = cmsis_dap_handle;
	bool write = write_words != NULL;
	uint16_t max_words = write ? asdp_max_write_words : asdp_max_read_words;
	*completed = 0;
	if (!andes_sdp || !max_words || !tap->enabled ||
			tap->ir_length < 4 || tap->ir_length > 32 ||
			jtag_tap_count_enabled() != 1)
		return ERROR_NOT_IMPLEMENTED;
	if (!asdp_connected || asdp_transport_error) {
		LOG_ERROR("ASDP connection is unusable; reinitialize before transferring memory");
		return ERROR_JTAG_DEVICE_ERROR;
	}
	if (!count || (address & 3) || (uint64_t)address + (uint64_t)count * 4 > UINT64_C(0x100000000)) {
		LOG_ERROR("Invalid ASDP memory transfer range");
		return ERROR_COMMAND_ARGUMENT_INVALID;
	}
	int retval = jtag_execute_queue();
	if (retval != ERROR_OK)
		return retval;
	if (tap_get_state() != TAP_IDLE) {
		LOG_ERROR("ASDP memory transfers require TAP_IDLE");
		return ERROR_JTAG_DEVICE_ERROR;
	}
	unsigned int window = cmsis_dap_quirk_mode ? 1 : dap->packet_count;
	struct {
		uint16_t tag;
		uint16_t count;
	} requests[MAX_PENDING_REQUESTS];
	uint32_t issued = 0;
	retval = ERROR_OK;
	while (issued < count && retval == ERROR_OK) {
		unsigned int n = 0;
		int timeout = TIMEOUT_MS + window * asdp_memory_timeout_ms;
		for (; n < window && issued < count; n++) {
			uint16_t size = MIN(count - issued, max_words);
			requests[n].tag = asdp_next_tag++;
			requests[n].count = size;
			memset(dap->command, 0, 14);
			dap->command[0] = asdp_memory_id;
			dap->command[1] = write ? 1 : 0;
			h_u16_to_le(dap->command + 2, requests[n].tag);
			dap->command[4] = tap->ir_length;
			h_u32_to_le(dap->command + 6, address + issued * 4);
			h_u16_to_le(dap->command + 10, size);
			h_u16_to_le(dap->command + 12, asdp_memory_timeout_ms);
			if (write) {
				for (uint16_t j = 0; j < size; j++)
					h_u32_to_le(dap->command + 14 + 4 * j, write_words[issued + j]);
			}
			dap->pending_fifo_put_idx = n;
			if (dap->backend->write(dap, 14 + (write ? 4 * size : 0), timeout) < 0)
				goto transport_error;
			issued += size;
		}
		for (unsigned int i = 0; i < n; i++) {
			dap->pending_fifo_get_idx = i;
			int length = dap->backend->read(dap, timeout, CMSIS_DAP_BLOCKING);
			if (length < 0)
				goto transport_error;
			uint8_t *response = dap->response;
			uint16_t done = length >= 8 ? le_to_h_u16(response + 4) : 0;
			uint8_t status = length >= 8 ? response[1] : 0xff;
			uint8_t phase = length >= 8 ? response[6] : 0xff;
			bool valid = length >= 8 && response[0] == asdp_memory_id &&
				le_to_h_u16(response + 2) == requests[i].tag &&
				response[7] == (write ? 1 : 0) && done <= requests[i].count &&
				(unsigned int)length >= 8u + (write ? 0 : 4u * done);
			if (status == 0)
				valid = valid && done == requests[i].count && !phase;
			else if (status >= 1 && status <= 3)
				valid = valid && !done && !phase;
			else if (status == 4)
				valid = valid && phase <= 2 &&
					(done < requests[i].count || phase == 0);
			else if (status == 5)
				valid = valid && done < requests[i].count && (phase == 1 || phase == 2);
			else
				valid = false;
			if (!valid) {
				LOG_ERROR("Malformed ASDP memory response for tag %u", requests[i].tag);
				retval = ERROR_JTAG_DEVICE_ERROR;
				continue;
			}
			if (retval == ERROR_OK) {
				if (!write) {
					for (uint16_t j = 0; j < done; j++)
						read_words[*completed + j] = le_to_h_u32(response + 8 + j * 4);
				}
				*completed += done;
			}
			if (status && retval == ERROR_OK) {
				if (status == 4 && done == requests[i].count)
					LOG_ERROR("ASDP memory %s cleanup failed after %u words completed",
						write ? "write" : "read", *completed);
				else
					LOG_ERROR("ASDP memory %s failed at 0x%08" PRIx32
						" (status %u, phase %u, %u words completed)",
						write ? "write" : "read", address + *completed * 4,
						status, phase, *completed);
				if (write && done < requests[i].count)
					LOG_ERROR("The interrupted write word may have changed; no retry performed");
				retval = status == 5 ? ERROR_TARGET_TIMEOUT : ERROR_JTAG_DEVICE_ERROR;
			}
			keep_alive();
		}
	}
	dap->pending_fifo_put_idx = dap->pending_fifo_get_idx = 0;
	if (retval == ERROR_OK) {
		memset(tap->cur_instr, 0, DIV_ROUND_UP(tap->ir_length, 8));
		buf_set_u32(tap->cur_instr, 0, tap->ir_length, 4);
		tap->bypass = false;
		tap_set_state(TAP_IDLE);
		tap_set_end_state(TAP_IDLE);
	} else {
		asdp_connected = false;
		memset(tap->cur_instr, 0xff, DIV_ROUND_UP(tap->ir_length, 8));
	}
	return retval;

transport_error:
	LOG_ERROR("ASDP memory transport failed; aborting without retry");
	dap->backend->cancel_all(dap);
	dap->pending_fifo_put_idx = dap->pending_fifo_get_idx = 0;
	asdp_connected = false;
	asdp_transport_error = true;
	memset(tap->cur_instr, 0xff, DIV_ROUND_UP(tap->ir_length, 8));
	return ERROR_JTAG_DEVICE_ERROR;
}

static int cmsis_dap_asdp_read_memory(struct jtag_tap *tap, uint32_t address,
		uint32_t count, uint32_t *words, uint32_t *completed)
{
	return cmsis_dap_asdp_transfer_memory(tap, address, count, words, NULL, completed);
}

static int cmsis_dap_asdp_write_memory(struct jtag_tap *tap, uint32_t address,
		uint32_t count, const uint32_t *words, uint32_t *completed)
{
	return cmsis_dap_asdp_transfer_memory(tap, address, count, NULL, words, completed);
}

static void cmsis_dap_asdp_set_tap_ir(struct jtag_tap *tap, uint8_t instruction)
{
	memset(tap->cur_instr, 0, DIV_ROUND_UP(tap->ir_length, 8));
	buf_set_u32(tap->cur_instr, 0, tap->ir_length, instruction);
	tap->bypass = false;
	tap_set_state(TAP_IDLE);
	tap_set_end_state(TAP_IDLE);
}

static int cmsis_dap_asdp_edmx_validate_operations(const uint8_t *operations,
		uint8_t operations_size, uint8_t operation_count, uint8_t *expected_output)
{
	unsigned int offset = 0;
	unsigned int output_size = 0;
	for (unsigned int i = 0; i < operation_count; i++) {
		if (offset >= operations_size)
			return ERROR_COMMAND_ARGUMENT_INVALID;
		uint8_t opcode = operations[offset];
		unsigned int size;
		switch (opcode) {
		case 0x01:
			if (offset + 2 <= operations_size && operations[offset + 1] > 0x0f)
				return ERROR_COMMAND_ARGUMENT_INVALID;
			size = 2;
			output_size += 4;
			break;
		case 0x03:
			if (offset + 2 <= operations_size && operations[offset + 1] > 0x7f)
				return ERROR_COMMAND_ARGUMENT_INVALID;
			size = 2;
			output_size += 4;
			break;
		case 0x02:
		case 0x04:
			size = 6;
			break;
		case 0x05:
			size = 1;
			output_size += 4;
			break;
		case 0x06:
			size = 5;
			break;
		case 0x07:
			size = 11;
			if (offset + size <= operations_size &&
					(operations[offset + 1] & ~0x81 ||
					((operations[offset + 1] & 1) ?
						operations[offset + 2] > 0x7f :
						operations[offset + 2] > 0x0f)))
				return ERROR_COMMAND_ARGUMENT_INVALID;
			break;
		case 0x10:
			if (offset + 3 > operations_size)
				return ERROR_COMMAND_ARGUMENT_INVALID;
			if ((operations[offset + 1] & ~3) || !operations[offset + 2])
				return ERROR_COMMAND_ARGUMENT_INVALID;
			if (operations[offset + 2] > asdp_edmx_max_repeat)
				return ERROR_NOT_IMPLEMENTED;
			size = 19 + ((operations[offset + 1] & 1) ?
				4 * operations[offset + 2] : 0);
			if (operations[offset + 1] & 2)
				output_size += 4 * operations[offset + 2];
			break;
		default:
			return ERROR_COMMAND_ARGUMENT_INVALID;
		}
		if (offset + size > operations_size)
			return ERROR_COMMAND_ARGUMENT_INVALID;
		offset += size;
	}
	if (offset != operations_size || output_size > UINT8_MAX)
		return ERROR_COMMAND_ARGUMENT_INVALID;
	*expected_output = output_size;
	return ERROR_OK;
}

static int cmsis_dap_asdp_edmx_output_prefix(const uint8_t *operations,
		uint8_t operations_size, uint8_t operation_count,
		uint8_t completed_operations, uint8_t completed_iterations,
		uint8_t *output_size)
{
	unsigned int offset = 0;
	unsigned int prefix_size = 0;
	for (unsigned int i = 0; i < operation_count; i++) {
		uint8_t opcode = operations[offset];
		unsigned int size;
		unsigned int operation_output = 0;
		if (opcode == 0x01 || opcode == 0x03) {
			size = 2;
			operation_output = 4;
		} else if (opcode == 0x02 || opcode == 0x04) {
			size = 6;
		} else if (opcode == 0x05) {
			size = 1;
			operation_output = 4;
		} else if (opcode == 0x06) {
			size = 5;
		} else if (opcode == 0x07) {
			size = 11;
		} else {
			uint8_t flags = operations[offset + 1];
			uint8_t repeat = operations[offset + 2];
			size = 19 + ((flags & 1) ? 4 * repeat : 0);
			if (flags & 2)
				operation_output = 4 * repeat;
		}

		if (i < completed_operations) {
			prefix_size += operation_output;
		} else if (i == completed_operations && completed_iterations) {
			if (opcode != 0x10 || !(operations[offset + 1] & 2) ||
					completed_iterations > operations[offset + 2])
				return ERROR_JTAG_DEVICE_ERROR;
			prefix_size += 4 * completed_iterations;
		}
		offset += size;
	}
	if (offset != operations_size || completed_operations > operation_count ||
			(completed_operations == operation_count && completed_iterations) ||
			prefix_size > UINT8_MAX)
		return ERROR_JTAG_DEVICE_ERROR;
	*output_size = prefix_size;
	return ERROR_OK;
}

static int cmsis_dap_asdp_edmx_decode_response(struct jtag_tap *tap,
		struct nds32_edm_request *request, uint16_t tag, unsigned int response_size,
		uint8_t expected_output, bool stop_latched, uint8_t *status_out)
{
	struct cmsis_dap *dap = cmsis_dap_handle;
	uint8_t *response = dap->response;
	if (response_size < 12)
		return ERROR_JTAG_DEVICE_ERROR;

	uint8_t status = response[1];
	uint8_t done = response[4];
	uint8_t iterations = response[5];
	uint8_t phase = response[6];
	uint8_t ir = response[7];
	uint32_t value = le_to_h_u32(response + 8);
	unsigned int available_data = response_size - 12;
	uint8_t data_size = 0;
	bool valid = response[0] == asdp_edmx_id &&
		le_to_h_u16(response + 2) == tag &&
		done <= request->operation_count &&
		available_data <= dap->packet_usable_size - 12;
	if (valid && cmsis_dap_asdp_edmx_output_prefix(request->operations,
			request->operations_size, request->operation_count, done, iterations,
			&data_size) != ERROR_OK)
		valid = false;
	if (valid)
		valid = data_size <= expected_output && available_data >= data_size;
	if (status == 0) {
		valid = valid && done == request->operation_count && !iterations && !phase &&
			ir < 16 && !value && data_size == expected_output;
	} else if (status == 1 || status == 2) {
		valid = valid && !done && !iterations && !phase && ir == 0xff &&
			!data_size;
	} else if (status == 4) {
		valid = valid && ir == 0xff && phase <= 4 &&
			iterations <= asdp_edmx_max_repeat;
	} else if (status == 5) {
		/* IR ff: the deadline expired before the first scan; nothing changed. */
		valid = valid && phase >= 1 && phase <= 4 &&
			iterations <= asdp_edmx_max_repeat &&
			(ir < 16 || (ir == 0xff && !done && !iterations && !data_size &&
				(phase == 1 || phase == 3)));
	} else if (status == 8) {
		valid = valid && phase == 4 && ir < 16 &&
			iterations <= asdp_edmx_max_repeat;
	} else {
		valid = false;
	}
	if (!valid)
		return ERROR_JTAG_DEVICE_ERROR;

	request->output_size = data_size;
	request->completed_operations = done;
	request->completed_iterations = iterations;
	request->failed_phase = phase;
	request->final_ir = ir;
	request->condition = value;
	if (data_size && request->output)
		memcpy(request->output, response + 12, data_size);
	*status_out = status;

	if (status == 0 || status == 5 || status == 8) {
		if (ir != 0xff)
			cmsis_dap_asdp_set_tap_ir(tap, ir);
		if (status == 5) {
			LOG_ERROR("ASDP EDMX operation timed out (phase %u, condition 0x%08"
				PRIx32 ")", phase, value);
			request->result = ERROR_TARGET_TIMEOUT;
		} else if (status == 8) {
			LOG_ERROR("ASDP EDMX operation stopped (condition 0x%08" PRIx32 ")", value);
			request->result = ERROR_TARGET_FAILURE;
		} else {
			request->result = ERROR_OK;
		}
		return ERROR_OK;
	}

	if (status == 1) {
		LOG_ERROR("ASDP EDMX rejected the operation list as malformed");
		request->result = ERROR_COMMAND_ARGUMENT_INVALID;
		return ERROR_OK;
	}
	if (status == 2 && stop_latched) {
		request->result = ERROR_TARGET_FAILURE;
		return ERROR_OK;
	}

	asdp_connected = false;
	memset(tap->cur_instr, 0xff, DIV_ROUND_UP(tap->ir_length, 8));
	tap_set_state(TAP_INVALID);
	if (status == 4) {
		LOG_ERROR("ASDP EDMX execution fault (phase %u); recover the adapter clock", phase);
		request->result = ERROR_JTAG_DEVICE_ERROR;
		return ERROR_OK;
	}
	if (status == 2)
		LOG_ERROR("ASDP EDMX rejected the operation list (owner/state/fault latch)");
	else
		LOG_ERROR("ASDP EDMX returned unsupported status 0x%02x", status);
	request->result = ERROR_JTAG_DEVICE_ERROR;
	return ERROR_OK;
}

static int cmsis_dap_asdp_edm_execute_batch(struct jtag_tap *tap,
		struct nds32_edm_request *requests, unsigned int request_count)
{
	struct cmsis_dap *dap = cmsis_dap_handle;
	if (!andes_sdp || !asdp_edmx_id || !asdp_edmx_max_operations ||
			!asdp_edmx_max_repeat || !tap->enabled ||
			tap->ir_length < 4 || tap->ir_length > 32 ||
			jtag_tap_count_enabled() != 1)
		return ERROR_NOT_IMPLEMENTED;
	if (!asdp_connected || asdp_transport_error) {
		LOG_ERROR("ASDP connection is unusable; reinitialize before EDMX operations");
		return ERROR_JTAG_DEVICE_ERROR;
	}
	if (!requests || !request_count || request_count > MAX_PENDING_REQUESTS)
		return ERROR_COMMAND_ARGUMENT_INVALID;

	uint8_t expected_outputs[MAX_PENDING_REQUESTS];
	uint16_t tags[MAX_PENDING_REQUESTS];
	for (unsigned int i = 0; i < request_count; i++) {
		struct nds32_edm_request *request = &requests[i];
		request->output_size = 0;
		request->completed_operations = 0;
		request->completed_iterations = 0;
		request->failed_phase = 0;
		request->final_ir = 0xff;
		request->condition = 0;
		request->result = ERROR_NOT_IMPLEMENTED;
		if (!request->operations || !request->operations_size ||
				!request->operation_count)
			return ERROR_COMMAND_ARGUMENT_INVALID;
		if (request->operation_count > asdp_edmx_max_operations)
			return ERROR_NOT_IMPLEMENTED;
		int retval = cmsis_dap_asdp_edmx_validate_operations(request->operations,
			request->operations_size, request->operation_count, &expected_outputs[i]);
		if (retval != ERROR_OK)
			return retval;
		if (expected_outputs[i] > request->output_capacity ||
				(expected_outputs[i] && !request->output))
			return ERROR_COMMAND_ARGUMENT_INVALID;
		if (12u + request->operations_size > dap->packet_usable_size ||
				expected_outputs[i] > dap->packet_usable_size - 12)
			return ERROR_NOT_IMPLEMENTED;
	}

	int retval = jtag_execute_queue();
	if (retval != ERROR_OK)
		return retval;
	if (tap_get_state() != TAP_IDLE) {
		LOG_ERROR("ASDP EDMX requires TAP_IDLE");
		return ERROR_JTAG_DEVICE_ERROR;
	}

	unsigned int window = cmsis_dap_quirk_mode ? 1 :
		MIN(dap->packet_count, MAX_PENDING_REQUESTS);
	if (!window)
		return ERROR_NOT_IMPLEMENTED;
	bool stop_latched = false;
	for (unsigned int base = 0; base < request_count;) {
		unsigned int n = MIN(window, request_count - base);
		int timeout = TIMEOUT_MS + asdp_edmx_timeout_ms;
		for (unsigned int i = 0; i < n; i++) {
			struct nds32_edm_request *request = &requests[base + i];
			tags[i] = asdp_next_tag++;
			dap->command[0] = asdp_edmx_id;
			dap->command[1] = (base + i == 0) ? 1 : 0;
			h_u16_to_le(dap->command + 2, tags[i]);
			dap->command[4] = tap->ir_length;
			dap->command[5] = request->operation_count;
			h_u16_to_le(dap->command + 6, asdp_edmx_timeout_ms);
			h_u32_to_le(dap->command + 8, request->stop_mask);
			memcpy(dap->command + 12, request->operations, request->operations_size);
			if (LOG_LEVEL_IS(LOG_LVL_DEBUG)) {
				char hex[3 * 64 + 1] = "";
				for (unsigned int j = 0; j < 12u + request->operations_size && j < 64; j++)
					snprintf(hex + 3 * j, 4, " %02x", dap->command[j]);
				LOG_DEBUG("ASDP EDMX request:%s", hex);
			}
			dap->pending_fifo_put_idx = i;
			if (dap->backend->write(dap, 12 + request->operations_size, timeout) < 0)
				goto transport_error;
		}
		for (unsigned int i = 0; i < n; i++) {
			struct nds32_edm_request *request = &requests[base + i];
			dap->pending_fifo_get_idx = i;
			int length = dap->backend->read(dap, timeout, CMSIS_DAP_BLOCKING);
			if (length < 0)
				goto transport_error;
			uint8_t status = 0xff;
			retval = cmsis_dap_asdp_edmx_decode_response(tap, request, tags[i],
				length, expected_outputs[base + i], stop_latched, &status);
			if (retval != ERROR_OK) {
				LOG_ERROR("Malformed ASDP EDMX response for tag %u", tags[i]);
				goto transport_error;
			}
			if (status == 2 || status == 4 || status == 5 || status == 8)
				stop_latched = true;
			keep_alive();
		}
		base += n;
		dap->pending_fifo_put_idx = dap->pending_fifo_get_idx = 0;
	}
	return ERROR_OK;

transport_error:
	LOG_ERROR("ASDP EDMX transport/protocol failed; aborting without retry");
	dap->backend->cancel_all(dap);
	dap->pending_fifo_put_idx = dap->pending_fifo_get_idx = 0;
	asdp_connected = false;
	asdp_transport_error = true;
	memset(tap->cur_instr, 0xff, DIV_ROUND_UP(tap->ir_length, 8));
	tap_set_state(TAP_INVALID);
	return ERROR_JTAG_DEVICE_ERROR;
}

static int cmsis_dap_asdp_edm_execute(struct jtag_tap *tap,
		const uint8_t *operations, uint8_t operations_size, uint8_t operation_count,
		uint32_t stop_mask, uint8_t *output, uint8_t output_capacity,
		uint8_t *output_size, uint8_t *completed_operations,
		uint8_t *completed_iterations, uint8_t *failed_phase,
		uint8_t *final_ir, uint32_t *condition)
{
	struct nds32_edm_request request = {
		.operations = operations,
		.operations_size = operations_size,
		.operation_count = operation_count,
		.stop_mask = stop_mask,
		.output = output,
		.output_capacity = output_capacity,
	};
	int retval = cmsis_dap_asdp_edm_execute_batch(tap, &request, 1);
	*output_size = request.output_size;
	*completed_operations = request.completed_operations;
	*completed_iterations = request.completed_iterations;
	*failed_phase = request.failed_phase;
	*final_ir = request.final_ir;
	*condition = request.condition;
	if (retval != ERROR_OK)
		return retval;
	return request.result;
}

static int cmsis_dap_asdp_tms(unsigned int count, const uint8_t *sequence)
{
	for (unsigned int offset = 0; offset < count;) {
		unsigned int bits = MIN(count - offset, 256);
		bits = MIN(bits, (cmsis_dap_handle->packet_usable_size - 2) * 8);
		uint8_t *command = cmsis_dap_handle->command;
		command[0] = asdp_tms_id;
		command[1] = bits == 256 ? 0 : bits;
		memset(command + 2, 0, DIV_ROUND_UP(bits, 8));
		bit_copy(command + 2, 0, sequence, offset, bits);
		int retval = cmsis_dap_asdp_xfer(2 + DIV_ROUND_UP(bits, 8), 2, bits);
		if (retval != ERROR_OK)
			return retval;
		offset += bits;
	}
	return ERROR_OK;
}

static int cmsis_dap_cmd_dap_swj_pins(uint8_t pins, uint8_t mask, uint32_t delay, uint8_t *input)
{
	uint8_t *command = cmsis_dap_handle->command;

	command[0] = CMD_DAP_SWJ_PINS;
	command[1] = pins;
	command[2] = mask;
	h_u32_to_le(&command[3], delay);

	int retval = cmsis_dap_xfer(cmsis_dap_handle, 7, 2);
	if (retval != ERROR_OK) {
		LOG_ERROR("CMSIS-DAP command CMD_DAP_SWJ_PINS failed.");
		return ERROR_JTAG_DEVICE_ERROR;
	}

	if (input)
		*input = cmsis_dap_handle->response[1];

	return ERROR_OK;
}

static int cmsis_dap_cmd_dap_swj_clock(uint32_t swj_clock)
{
	uint8_t *command = cmsis_dap_handle->command;

	/* set clock in Hz */
	swj_clock *= 1000;

	command[0] = CMD_DAP_SWJ_CLOCK;
	h_u32_to_le(&command[1], swj_clock);

	int retval = cmsis_dap_xfer(cmsis_dap_handle, 5, 2);
	if (retval != ERROR_OK || cmsis_dap_handle->response[1] != DAP_OK) {
		LOG_ERROR("CMSIS-DAP command CMD_DAP_SWJ_CLOCK failed.");
		return ERROR_JTAG_DEVICE_ERROR;
	}

	return ERROR_OK;
}

/* clock a sequence of bits out on TMS, to change JTAG states */
static int cmsis_dap_cmd_dap_swj_sequence(unsigned int s_len, const uint8_t *sequence)
{
	if (andes_sdp)
		return cmsis_dap_asdp_tms(s_len, sequence);

	uint8_t *command = cmsis_dap_handle->command;

#ifdef CMSIS_DAP_JTAG_DEBUG
	LOG_DEBUG("cmsis-dap TMS sequence: len=%d", s_len);
	for (unsigned int i = 0; i < DIV_ROUND_UP(s_len, 8); ++i)
		printf("%02X ", sequence[i]);

	printf("\n");
#endif

	command[0] = CMD_DAP_SWJ_SEQ;
	command[1] = s_len;
	bit_copy(&command[2], 0, sequence, 0, s_len);

	int retval = cmsis_dap_xfer(cmsis_dap_handle, 2 + DIV_ROUND_UP(s_len, 8), 2);
	if (retval != ERROR_OK || cmsis_dap_handle->response[1] != DAP_OK)
		return ERROR_FAIL;

	return ERROR_OK;
}

static int cmsis_dap_cmd_dap_info(uint8_t info, uint8_t **data)
{
	uint8_t *command = cmsis_dap_handle->command;

	command[0] = CMD_DAP_INFO;
	command[1] = info;

	int retval = cmsis_dap_xfer(cmsis_dap_handle, 2, 2);
	if (retval != ERROR_OK) {
		LOG_ERROR("CMSIS-DAP command CMD_INFO failed.");
		return ERROR_JTAG_DEVICE_ERROR;
	}

	unsigned int info_size = cmsis_dap_handle->response[1];
	if (2 + info_size > cmsis_dap_handle->response_size) {
		LOG_ERROR("CMSIS-DAP CMD_INFO payload (size %u) does not fit into response (size %u)",
				  info_size, cmsis_dap_handle->response_size);
		return ERROR_JTAG_DEVICE_ERROR;
	}
	*data = &cmsis_dap_handle->response[1];

	return ERROR_OK;
}

static int cmsis_dap_cmd_dap_led(uint8_t led, uint8_t state)
{
	uint8_t *command = cmsis_dap_handle->command;

	command[0] = CMD_DAP_LED;
	command[1] = led;
	command[2] = state;

	int retval = cmsis_dap_xfer(cmsis_dap_handle, 3, 2);
	if (retval != ERROR_OK || cmsis_dap_handle->response[1] != DAP_OK) {
		LOG_ERROR("CMSIS-DAP command CMD_LED failed.");
		return ERROR_JTAG_DEVICE_ERROR;
	}

	return ERROR_OK;
}

static int cmsis_dap_cmd_dap_connect(uint8_t mode)
{
	uint8_t *command = cmsis_dap_handle->command;

	command[0] = CMD_DAP_CONNECT;
	command[1] = mode;

	int retval = cmsis_dap_xfer(cmsis_dap_handle, 2, 2);
	if (retval != ERROR_OK) {
		LOG_ERROR("CMSIS-DAP command CMD_CONNECT failed.");
		return ERROR_JTAG_DEVICE_ERROR;
	}

	if (cmsis_dap_handle->response[1] != mode) {
		LOG_ERROR("CMSIS-DAP failed to connect in mode (%d)", mode);
		return ERROR_JTAG_DEVICE_ERROR;
	}

	return ERROR_OK;
}

static int cmsis_dap_cmd_dap_disconnect(void)
{
	uint8_t *command = cmsis_dap_handle->command;

	command[0] = CMD_DAP_DISCONNECT;

	int retval = cmsis_dap_xfer(cmsis_dap_handle, 1, 2);
	if (retval != ERROR_OK || cmsis_dap_handle->response[1] != DAP_OK) {
		LOG_ERROR("CMSIS-DAP command CMD_DISCONNECT failed.");
		return ERROR_JTAG_DEVICE_ERROR;
	}

	return ERROR_OK;
}

static int cmsis_dap_cmd_dap_tfer_configure(uint8_t idle, uint16_t retry_count, uint16_t match_retry)
{
	uint8_t *command = cmsis_dap_handle->command;

	command[0] = CMD_DAP_TFER_CONFIGURE;
	command[1] = idle;
	h_u16_to_le(&command[2], retry_count);
	h_u16_to_le(&command[4], match_retry);

	int retval = cmsis_dap_xfer(cmsis_dap_handle, 6, 2);
	if (retval != ERROR_OK || cmsis_dap_handle->response[1] != DAP_OK) {
		LOG_ERROR("CMSIS-DAP command CMD_TFER_Configure failed.");
		return ERROR_JTAG_DEVICE_ERROR;
	}

	return ERROR_OK;
}

static int cmsis_dap_cmd_dap_swd_configure(uint8_t cfg)
{
	uint8_t *command = cmsis_dap_handle->command;

	command[0] = CMD_DAP_SWD_CONFIGURE;
	command[1] = cfg;

	int retval = cmsis_dap_xfer(cmsis_dap_handle, 2, 2);
	if (retval != ERROR_OK || cmsis_dap_handle->response[1] != DAP_OK) {
		LOG_ERROR("CMSIS-DAP command CMD_SWD_Configure failed.");
		return ERROR_JTAG_DEVICE_ERROR;
	}

	return ERROR_OK;
}

#if 0
static int cmsis_dap_cmd_dap_delay(uint16_t delay_us)
{
	uint8_t *command = cmsis_dap_handle->command;

	command[0] = CMD_DAP_DELAY;
	h_u16_to_le(&command[1], delay_us);

	int retval = cmsis_dap_xfer(cmsis_dap_handle, 3, 2);
	if (retval != ERROR_OK || cmsis_dap_handle->response[1] != DAP_OK) {
		LOG_ERROR("CMSIS-DAP command CMD_Delay failed.");
		return ERROR_JTAG_DEVICE_ERROR;
	}

	return ERROR_OK;
}
#endif

static int cmsis_dap_metacmd_targetsel(uint32_t instance_id)
{
	uint8_t *command = cmsis_dap_handle->command;
	const uint32_t seq_rd = 0x80, seq_wr = 0x00;

	/* SWD multi-drop requires a transfer ala CMD_DAP_TFER,
	but with no expectation of an SWD ACK response.  In
	CMSIS-DAP v1.20 and v2.00, CMD_DAP_SWD_SEQUENCE was
	added to allow this special sequence to be generated.
	The purpose of this operation is to select the target
	corresponding to the instance_id that is written */

	LOG_DEBUG_IO("DP write reg TARGETSEL %" PRIx32, instance_id);

	size_t idx = 0;
	command[idx++] = CMD_DAP_SWD_SEQUENCE;
	command[idx++] = 3;	/* sequence count */

	/* sequence 0: packet request for TARGETSEL */
	command[idx++] = seq_wr | 8;
	command[idx++] = SWD_CMD_START | swd_cmd(false, false, DP_TARGETSEL) | SWD_CMD_STOP | SWD_CMD_PARK;

	/* sequence 1: read Trn ACK Trn, no expectation for target to ACK  */
	command[idx++] = seq_rd | 5;

	/* sequence 2: WDATA plus parity */
	command[idx++] = seq_wr | (32 + 1);
	h_u32_to_le(command + idx, instance_id);
	idx += 4;
	command[idx++] = parity_u32(instance_id);

	int retval = cmsis_dap_xfer(cmsis_dap_handle, idx, 2);
	if (retval != ERROR_OK || cmsis_dap_handle->response[1] != DAP_OK) {
		LOG_ERROR("CMSIS-DAP command SWD_Sequence failed.");
		return ERROR_JTAG_DEVICE_ERROR;
	}

	return ERROR_OK;
}

/**
 * Sets the SWO transport mode.
 * @param[in] transport     The transport mode. Can be None, SWO_Data or
 *                          WinUSB (requires CMSIS-DAP v2).
 */
static int cmsis_dap_cmd_dap_swo_transport(uint8_t transport)
{
	uint8_t *command = cmsis_dap_handle->command;

	command[0] = CMD_DAP_SWO_TRANSPORT;
	command[1] = transport;

	int retval = cmsis_dap_xfer(cmsis_dap_handle, 2, 2);
	if (retval != ERROR_OK || cmsis_dap_handle->response[1] != DAP_OK) {
		LOG_ERROR("CMSIS-DAP: command CMD_SWO_Transport(%d) failed.", transport);
		return ERROR_JTAG_DEVICE_ERROR;
	}

	return ERROR_OK;
}

/**
 * Sets the SWO trace capture mode.
 * @param[in] mode          Trace capture mode. Can be UART or MANCHESTER.
 */
static int cmsis_dap_cmd_dap_swo_mode(uint8_t mode)
{
	uint8_t *command = cmsis_dap_handle->command;

	command[0] = CMD_DAP_SWO_MODE;
	command[1] = mode;

	int retval = cmsis_dap_xfer(cmsis_dap_handle, 2, 2);
	if (retval != ERROR_OK || cmsis_dap_handle->response[1] != DAP_OK) {
		LOG_ERROR("CMSIS-DAP: command CMD_SWO_Mode(%d) failed.", mode);
		return ERROR_JTAG_DEVICE_ERROR;
	}

	return ERROR_OK;
}

/**
 * Sets the baudrate for capturing SWO trace data.
 * Can be called iteratively to determine supported baudrates.
 * @param[in]  in_baudrate  Requested baudrate.
 * @param[out] dev_baudrate Actual baudrate or 0 (baudrate not configured).
 *                          When requested baudrate is not achievable the
 *                          closest configured baudrate can be returned or
 *                          0 which indicates that baudrate was not configured.
 */
static int cmsis_dap_cmd_dap_swo_baudrate(
					uint32_t in_baudrate,
					uint32_t *dev_baudrate)
{
	uint8_t *command = cmsis_dap_handle->command;

	command[0] = CMD_DAP_SWO_BAUDRATE;
	h_u32_to_le(&command[1], in_baudrate);

	int retval = cmsis_dap_xfer(cmsis_dap_handle, 5, 2);
	uint32_t rvbr = le_to_h_u32(&cmsis_dap_handle->response[1]);
	if (retval != ERROR_OK || rvbr == 0) {
		LOG_ERROR("CMSIS-DAP: command CMD_SWO_Baudrate(%u) -> %u failed.", in_baudrate, rvbr);
		if (dev_baudrate)
			*dev_baudrate = 0;
		return ERROR_JTAG_DEVICE_ERROR;
	}

	if (dev_baudrate)
		*dev_baudrate = rvbr;

	return ERROR_OK;
}

/**
 * Controls the SWO trace data capture.
 * @param[in] control       Start or stop a trace. Starting capture automatically
 *                          flushes any existing trace data in buffers which has
 *                          not yet been read.
 */
static int cmsis_dap_cmd_dap_swo_control(uint8_t control)
{
	uint8_t *command = cmsis_dap_handle->command;

	command[0] = CMD_DAP_SWO_CONTROL;
	command[1] = control;

	int retval = cmsis_dap_xfer(cmsis_dap_handle, 2, 2);
	if (retval != ERROR_OK || cmsis_dap_handle->response[1] != DAP_OK) {
		LOG_ERROR("CMSIS-DAP: command CMD_SWO_Control(%d) failed.", control);
		return ERROR_JTAG_DEVICE_ERROR;
	}

	return ERROR_OK;
}

/**
 * Reads the SWO trace status.
 * @param[out] trace_status The trace's status.
 *                          Bit0: Trace Capture (1 - active, 0 - inactive).
 *                          Bit6: Trace Stream Error.
 *                          Bit7: Trace Buffer Overrun.
 * @param[out] trace_count  Number of bytes in Trace Buffer (not yet read).
 */
static int cmsis_dap_cmd_dap_swo_status(
					uint8_t *trace_status,
					size_t *trace_count)
{
	uint8_t *command = cmsis_dap_handle->command;

	command[0] = CMD_DAP_SWO_STATUS;

	int retval = cmsis_dap_xfer(cmsis_dap_handle, 1, 6);
	if (retval != ERROR_OK) {
		LOG_ERROR("CMSIS-DAP: command CMD_SWO_Status failed.");
		return ERROR_JTAG_DEVICE_ERROR;
	}

	if (trace_status)
		*trace_status = cmsis_dap_handle->response[1];
	if (trace_count)
		*trace_count = le_to_h_u32(&cmsis_dap_handle->response[2]);

	return ERROR_OK;
}

/**
 * Reads the captured SWO trace data from Trace Buffer.
 * @param[in]  max_trace_count Maximum number of Trace Data bytes to read.
 * @param[out] trace_status The trace's status.
 * @param[out] trace_count  Number of Trace Data bytes read.
 * @param[out] data         Trace Data bytes read.
 */
static int cmsis_dap_cmd_dap_swo_data(
					size_t max_trace_count,
					uint8_t *trace_status,
					size_t *trace_count,
					uint8_t *data)
{
	uint8_t *command = cmsis_dap_handle->command;

	command[0] = CMD_DAP_SWO_DATA;
	h_u16_to_le(&command[1], max_trace_count);

	int retval = cmsis_dap_xfer(cmsis_dap_handle, 3, 4);
	if (retval != ERROR_OK) {
		LOG_ERROR("CMSIS-DAP: command CMD_SWO_Data failed.");
		return ERROR_JTAG_DEVICE_ERROR;
	}

	size_t count = le_to_h_u16(&cmsis_dap_handle->response[2]);
	if (count > max_trace_count) {
		LOG_WARNING("CMSIS-DAP: CMD_SWO_Data returned more %zu than requested %zu",
					count, max_trace_count);
		count = max_trace_count;
	}
	if (4 + count > cmsis_dap_handle->response_size) {
		LOG_ERROR("CMSIS-DAP: CMD_SWO_Data payload (size %zu) does not fit into response (size %u)",
				  count, cmsis_dap_handle->response_size);
		return ERROR_JTAG_DEVICE_ERROR;
	}

	*trace_status = cmsis_dap_handle->response[1];
	*trace_count = count;

	if (count > 0)
		memcpy(data, &cmsis_dap_handle->response[4], count);

	return ERROR_OK;
}

static void cmsis_dap_swd_discard_all_pending(struct cmsis_dap *dap)
{
	for (unsigned int i = 0; i < MAX_PENDING_REQUESTS; i++)
		dap->pending_fifo[i].transfer_count = 0;

	dap->pending_fifo_put_idx = 0;
	dap->pending_fifo_get_idx = 0;
	dap->pending_fifo_block_count = 0;
}

static void cmsis_dap_swd_cancel_transfers(struct cmsis_dap *dap)
{
	dap->backend->cancel_all(dap);
	cmsis_dap_flush_read(dap);
	cmsis_dap_swd_discard_all_pending(dap);
}

static void cmsis_dap_swd_write_from_queue(struct cmsis_dap *dap)
{
	uint8_t *command = dap->command;
	struct pending_request_block *block = &dap->pending_fifo[dap->pending_fifo_put_idx];

	assert(dap->write_count + dap->read_count == block->transfer_count);

	/* Reset packet size check counters for the next packet */
	dap->write_count = 0;
	dap->read_count = 0;

	LOG_DEBUG_IO("Executing %d queued transactions from FIFO index %u%s",
				 block->transfer_count, dap->pending_fifo_put_idx,
				 cmsis_dap_handle->swd_cmds_differ ? "" : ", same swd ops");

	if (queued_retval != ERROR_OK) {
		LOG_DEBUG("Skipping due to previous errors: %d", queued_retval);
		goto skip;
	}

	if (block->transfer_count == 0) {
		LOG_ERROR("internal: write an empty queue?!");
		goto skip;
	}

	bool block_cmd = !cmsis_dap_handle->swd_cmds_differ
					 && block->transfer_count >= CMD_DAP_TFER_BLOCK_MIN_OPS;
	block->command = block_cmd ? CMD_DAP_TFER_BLOCK : CMD_DAP_TFER;

	command[0] = block->command;
	command[1] = 0x00;	/* DAP Index */

	unsigned int idx;
	if (block_cmd) {
		h_u16_to_le(&command[2], block->transfer_count);
		idx = 4;	/* The first transfer will store the common DAP register */
	} else {
		command[2] = block->transfer_count;
		idx = 3;
	}

	for (unsigned int i = 0; i < block->transfer_count; i++) {
		struct pending_transfer_result *transfer = &(block->transfers[i]);
		uint8_t cmd = transfer->cmd;
		uint32_t data = transfer->data;

		LOG_DEBUG_IO("%s %s reg %x %" PRIx32,
				cmd & SWD_CMD_APNDP ? "AP" : "DP",
				cmd & SWD_CMD_RNW ? "read" : "write",
			  (cmd & SWD_CMD_A32) >> 1, data);

		/* When proper WAIT handling is implemented in the
		 * common SWD framework, this kludge can be
		 * removed. However, this might lead to minor
		 * performance degradation as the adapter wouldn't be
		 * able to automatically retry anything (because ARM
		 * has forgotten to implement sticky error flags
		 * clearing). See also comments regarding
		 * cmsis_dap_cmd_dap_tfer_configure() and
		 * cmsis_dap_cmd_dap_swd_configure() in
		 * cmsis_dap_init().
		 */
		if (!(cmd & SWD_CMD_RNW) &&
		    !(cmd & SWD_CMD_APNDP) &&
		    (cmd & SWD_CMD_A32) >> 1 == DP_CTRL_STAT &&
		    (data & CORUNDETECT)) {
			LOG_DEBUG("refusing to enable sticky overrun detection");
			data &= ~CORUNDETECT;
		}

		if (!block_cmd || i == 0)
			command[idx++] = (cmd >> 1) & 0x0f;

		if (!(cmd & SWD_CMD_RNW)) {
			h_u32_to_le(&command[idx], data);
			idx += 4;
		}
	}

	int retval = dap->backend->write(dap, idx, TIMEOUT_MS);
	if (retval < 0) {
		queued_retval = retval;
		goto skip;
	}

	unsigned int packet_count = cmsis_dap_quirk_mode ? 1 : dap->packet_count;
	dap->pending_fifo_put_idx = (dap->pending_fifo_put_idx + 1) % packet_count;
	dap->pending_fifo_block_count++;
	if (dap->pending_fifo_block_count > packet_count)
		LOG_ERROR("internal: too much pending writes %u", dap->pending_fifo_block_count);

	return;

skip:
	block->transfer_count = 0;
}

static unsigned int cmsis_dap_tfer_cmd_size(unsigned int write_count,
							unsigned int read_count, bool block_tfer)
{
	unsigned int size;
	if (block_tfer) {
		size = 5;						/* DAP_TransferBlock header */
		size += write_count * 4;		/* data */
	} else {
		size = 3;						/* DAP_Transfer header */
		size += write_count * (1 + 4);	/* DAP register + data */
		size += read_count;				/* DAP register */
	}
	return size;
}

static unsigned int cmsis_dap_tfer_resp_size(unsigned int write_count,
							unsigned int read_count, bool block_tfer)
{
	unsigned int size;
	if (block_tfer)
		size = 4;						/* DAP_TransferBlock response header */
	else
		size = 3;						/* DAP_Transfer response header */

	size += read_count * 4;				/* data */
	return size;
}

static void cmsis_dap_swd_read_process(struct cmsis_dap *dap, enum cmsis_dap_blocking blocking)
{
	int retval;
	struct pending_request_block *block = &dap->pending_fifo[dap->pending_fifo_get_idx];

	if (dap->pending_fifo_block_count == 0) {
		LOG_ERROR("internal: no pending write when reading?!");
		return;
	}

	if (queued_retval != ERROR_OK) {
		/* keep reading blocks until the pipeline is empty */
		retval = dap->backend->read(dap, CMSIS_DAP_TIMEOUT_SHORT_MS,
				CMSIS_DAP_BLOCKING);
		if (retval == ERROR_TIMEOUT_REACHED || retval == 0) {
			/* timeout means that we flushed the pipeline,
			 * we can safely discard remaining pending requests */
			cmsis_dap_swd_discard_all_pending(dap);
			return;
		}
		goto skip;
	}

	/* get reply */
	retval = dap->backend->read(dap, TIMEOUT_MS, blocking);
	bool timeout = (retval == ERROR_TIMEOUT_REACHED || retval == 0);
	if (timeout && blocking == CMSIS_DAP_NON_BLOCKING)
		return;

	if (retval <= 0) {
		LOG_DEBUG("error reading adapter response");
		queued_retval = ERROR_FAIL;
		if (timeout) {
			/* timeout means that we flushed the pipeline,
			 * we can safely discard remaining pending requests */
			cmsis_dap_swd_discard_all_pending(dap);
			return;
		}
		goto skip;
	}

	uint8_t *resp = dap->response;
	if (resp[0] != block->command) {
		LOG_ERROR("CMSIS-DAP command mismatch. Expected 0x%" PRIx8
				  "	received 0x%" PRIx8, block->command, resp[0]);
		cmsis_dap_swd_cancel_transfers(dap);
		queued_retval = ERROR_FAIL;
		return;
	}

	unsigned int resp_size = retval;
	bool block_cmd = (block->command == CMD_DAP_TFER_BLOCK);
	unsigned int expect_hdr_size = cmsis_dap_tfer_resp_size(0, 0, block_cmd);
	if (resp_size < expect_hdr_size) {
		LOG_ERROR("CMSIS-DAP too short response: expected header %u, got %u",
				  expect_hdr_size, resp_size);
		cmsis_dap_swd_cancel_transfers(dap);
		queued_retval = ERROR_JTAG_DEVICE_ERROR;
		return;
	}

	unsigned int transfer_count;
	unsigned int idx;
	if (block->command == CMD_DAP_TFER_BLOCK) {
		transfer_count = le_to_h_u16(&resp[1]);
		idx = 3;
	} else {
		transfer_count = resp[1];
		idx = 2;
	}
	if (resp[idx] & 0x08) {
		LOG_DEBUG("CMSIS-DAP Protocol Error @ %d (wrong parity)", transfer_count);
		queued_retval = ERROR_FAIL;
		goto skip;
	}
	uint8_t ack = resp[idx++] & 0x07;
	if (ack != SWD_ACK_OK) {
		LOG_DEBUG("SWD ack not OK @ %d %s", transfer_count,
			  ack == SWD_ACK_WAIT ? "WAIT" : ack == SWD_ACK_FAULT ? "FAULT" : "JUNK");
		queued_retval = swd_ack_to_error_code(ack);
		/* TODO: use results of transfers completed before the error occurred? */
		goto skip;
	}

	if (block->transfer_count != transfer_count) {
		LOG_ERROR("CMSIS-DAP transfer count mismatch: expected %d, got %d",
			  block->transfer_count, transfer_count);
		cmsis_dap_swd_cancel_transfers(dap);
		queued_retval = ERROR_FAIL;
		return;
	}

	LOG_DEBUG_IO("Received results of %d queued transactions FIFO index %u, %s mode",
				 transfer_count, dap->pending_fifo_get_idx,
				 blocking ? "blocking" : "nonblocking");

	for (unsigned int i = 0; i < transfer_count; i++) {
		struct pending_transfer_result *transfer = &(block->transfers[i]);
		if (transfer->cmd & SWD_CMD_RNW) {
			static uint32_t last_read;
			if (idx + 4 > resp_size) {
				LOG_ERROR("CMSIS-DAP too short response: expected at least %u, got %u",
						  idx + 4, resp_size);
				cmsis_dap_swd_cancel_transfers(dap);
				queued_retval = ERROR_JTAG_DEVICE_ERROR;
				return;
			}
			uint32_t data = le_to_h_u32(&resp[idx]);
			uint32_t tmp = data;
			idx += 4;

			LOG_DEBUG_IO("Read result: %" PRIx32, data);

			/* Imitate posted AP reads */
			if ((transfer->cmd & SWD_CMD_APNDP) ||
			    ((transfer->cmd & SWD_CMD_A32) >> 1 == DP_RDBUFF)) {
				tmp = last_read;
				last_read = data;
			}

			if (transfer->buffer)
				*(uint32_t *)(transfer->buffer) = tmp;
		}
	}

skip:
	block->transfer_count = 0;
	if (!cmsis_dap_quirk_mode && dap->packet_count > 1)
		dap->pending_fifo_get_idx = (dap->pending_fifo_get_idx + 1) % dap->packet_count;
	dap->pending_fifo_block_count--;
}

static int cmsis_dap_swd_run_queue(void)
{
	if (cmsis_dap_handle->write_count + cmsis_dap_handle->read_count) {
		if (cmsis_dap_handle->pending_fifo_block_count)
			cmsis_dap_swd_read_process(cmsis_dap_handle, CMSIS_DAP_NON_BLOCKING);

		cmsis_dap_swd_write_from_queue(cmsis_dap_handle);
	}

	while (cmsis_dap_handle->pending_fifo_block_count)
		cmsis_dap_swd_read_process(cmsis_dap_handle, CMSIS_DAP_BLOCKING);

	cmsis_dap_handle->pending_fifo_put_idx = 0;
	cmsis_dap_handle->pending_fifo_get_idx = 0;

	int retval = queued_retval;
	queued_retval = ERROR_OK;

	return retval;
}

static void cmsis_dap_swd_queue_cmd(uint8_t cmd, uint32_t *dst, uint32_t data)
{
	/* TARGETSEL register write cannot be queued */
	if (swd_cmd(false, false, DP_TARGETSEL) == cmd) {
		queued_retval = cmsis_dap_swd_run_queue();

		cmsis_dap_metacmd_targetsel(data);
		return;
	}

	/* Compute sizes of the DAP Transfer command and the expected response
	 * for all queued and this operation */
	unsigned int write_count = cmsis_dap_handle->write_count;
	unsigned int read_count = cmsis_dap_handle->read_count;
	bool block_cmd;
	if (write_count + read_count < CMD_DAP_TFER_BLOCK_MIN_OPS)
		block_cmd = false;
	else
		block_cmd = !cmsis_dap_handle->swd_cmds_differ
					&& cmd == cmsis_dap_handle->common_swd_cmd;

	if (cmd & SWD_CMD_RNW)
		read_count++;
	else
		write_count++;

	unsigned int cmd_size = cmsis_dap_tfer_cmd_size(write_count, read_count,
													block_cmd);
	unsigned int resp_size = cmsis_dap_tfer_resp_size(write_count, read_count,
													block_cmd);
	unsigned int max_transfer_count = block_cmd ? 65535 : 255;

	/* Does the DAP Transfer command and also its expected response fit into one packet? */
	if (cmd_size > tfer_max_command_size
			|| resp_size > tfer_max_response_size
			|| write_count + read_count > max_transfer_count) {
		if (cmsis_dap_handle->pending_fifo_block_count)
			cmsis_dap_swd_read_process(cmsis_dap_handle, CMSIS_DAP_NON_BLOCKING);

		/* Not enough room in the queue. Run the queue. */
		cmsis_dap_swd_write_from_queue(cmsis_dap_handle);

		unsigned int packet_count = cmsis_dap_quirk_mode ? 1 : cmsis_dap_handle->packet_count;
		if (cmsis_dap_handle->pending_fifo_block_count >= packet_count)
			cmsis_dap_swd_read_process(cmsis_dap_handle, CMSIS_DAP_BLOCKING);
	}

	assert(cmsis_dap_handle->pending_fifo[cmsis_dap_handle->pending_fifo_put_idx].transfer_count < pending_queue_len);

	if (queued_retval != ERROR_OK)
		return;

	struct pending_request_block *block = &cmsis_dap_handle->pending_fifo[cmsis_dap_handle->pending_fifo_put_idx];
	struct pending_transfer_result *transfer = &(block->transfers[block->transfer_count]);
	transfer->data = data;
	transfer->cmd = cmd;
	if (block->transfer_count == 0) {
		cmsis_dap_handle->swd_cmds_differ = false;
		cmsis_dap_handle->common_swd_cmd = cmd;
	} else if (cmd != cmsis_dap_handle->common_swd_cmd) {
		cmsis_dap_handle->swd_cmds_differ = true;
	}

	if (cmd & SWD_CMD_RNW) {
		/* Queue a read transaction */
		transfer->buffer = dst;
		cmsis_dap_handle->read_count++;
	} else {
		cmsis_dap_handle->write_count++;
	}
	block->transfer_count++;
}

static int cmsis_dap_swd_write_reg(uint8_t cmd, uint32_t value, uint32_t ap_delay_clk)
{
	assert(!(cmd & SWD_CMD_RNW));
	cmsis_dap_swd_queue_cmd(cmd, NULL, value);

	return ERROR_OK;	/* TODO: return error instead of queuing it */
}

static int cmsis_dap_swd_read_reg(uint8_t cmd, uint32_t *value, uint32_t ap_delay_clk)
{
	assert(cmd & SWD_CMD_RNW);
	cmsis_dap_swd_queue_cmd(cmd, value, 0);

	return ERROR_OK;	/* TODO: return error instead of queuing it */
}

static int cmsis_dap_get_serial_info(void)
{
	uint8_t *data;

	int retval = cmsis_dap_cmd_dap_info(INFO_ID_SERNUM, &data);
	if (retval != ERROR_OK)
		return retval;

	if (data[0]) /* strlen */
		LOG_INFO("CMSIS-DAP: Serial# = %.*s", data[0], &data[1]);

	return ERROR_OK;
}

static int cmsis_dap_get_version_info(void)
{
	uint8_t *data;

	/* INFO_ID_FW_VER - string */
	int retval = cmsis_dap_cmd_dap_info(INFO_ID_FW_VER, &data);
	if (retval != ERROR_OK)
		return retval;

	if (data[0]) /* strlen */
		LOG_INFO("CMSIS-DAP: FW Version = %.*s", data[0], &data[1]);

	return ERROR_OK;
}

static int cmsis_dap_get_caps_info(void)
{
	uint8_t *data;

	/* INFO_ID_CAPS - byte */
	int retval = cmsis_dap_cmd_dap_info(INFO_ID_CAPS, &data);
	if (retval != ERROR_OK)
		return retval;

	if (data[0] == 1 || data[0] == 2) {
		uint16_t caps = data[1];
		if (data[0] == 2)
			caps |= (uint16_t)data[2] << 8;

		cmsis_dap_handle->caps = caps;

		for (unsigned int i = 0; i < INFO_CAPS__NUM_CAPS; ++i) {
			if (caps & BIT(i))
				LOG_INFO("CMSIS-DAP: %s", info_caps_str[i]);
		}
	}

	return ERROR_OK;
}

static int cmsis_dap_get_swo_buf_sz(uint32_t *swo_buf_sz)
{
	uint8_t *data;

	/* INFO_ID_SWO_BUF_SZ - word */
	int retval = cmsis_dap_cmd_dap_info(INFO_ID_SWO_BUF_SZ, &data);
	if (retval != ERROR_OK)
		return retval;

	if (data[0] != 4)
		return ERROR_FAIL;

	*swo_buf_sz = le_to_h_u32(&data[1]);

	LOG_INFO("CMSIS-DAP: SWO Trace Buffer Size = %u bytes", *swo_buf_sz);

	return ERROR_OK;
}

static int cmsis_dap_get_status(void)
{
	uint8_t d;

	int retval = cmsis_dap_cmd_dap_swj_pins(0, 0, 0, &d);

	if (retval == ERROR_OK) {
		LOG_INFO("SWCLK/TCK = %d SWDIO/TMS = %d TDI = %d TDO = %d nTRST = %d nRESET = %d",
			(d & SWJ_PIN_TCK) ? 1 : 0,
			(d & SWJ_PIN_TMS) ? 1 : 0,
			(d & SWJ_PIN_TDI) ? 1 : 0,
			(d & SWJ_PIN_TDO) ? 1 : 0,
			(d & SWJ_PIN_TRST) ? 1 : 0,
			(d & SWJ_PIN_SRST) ? 1 : 0);
	}

	return retval;
}

static int cmsis_dap_swd_switch_seq(enum swd_special_seq seq)
{
	const uint8_t *s;
	unsigned int s_len;
	int retval;

	if (swd_mode)
		queued_retval = cmsis_dap_swd_run_queue();

	if (cmsis_dap_quirk_mode && seq != LINE_RESET &&
			(output_pins & (SWJ_PIN_SRST | SWJ_PIN_TRST))
				== (SWJ_PIN_SRST | SWJ_PIN_TRST)) {
		/* Following workaround deasserts reset on most adapters.
		 * Do not reconnect if a reset line is active!
		 * Reconnecting would break connecting under reset. */

		/* First disconnect before connecting, Atmel EDBG needs it for SAMD/R/L/C */
		cmsis_dap_cmd_dap_disconnect();

		/* When we are reconnecting, DAP_Connect needs to be rerun, at
		 * least on Keil ULINK-ME */
		retval = cmsis_dap_cmd_dap_connect(CONNECT_SWD);
		if (retval != ERROR_OK)
			return retval;
	}

	switch (seq) {
	case LINE_RESET:
		LOG_DEBUG_IO("SWD line reset");
		s = swd_seq_line_reset;
		s_len = swd_seq_line_reset_len;
		break;
	case JTAG_TO_SWD:
		LOG_DEBUG("JTAG-to-SWD");
		s = swd_seq_jtag_to_swd;
		s_len = swd_seq_jtag_to_swd_len;
		break;
	case JTAG_TO_DORMANT:
		LOG_DEBUG("JTAG-to-DORMANT");
		s = swd_seq_jtag_to_dormant;
		s_len = swd_seq_jtag_to_dormant_len;
		break;
	case SWD_TO_JTAG:
		LOG_DEBUG("SWD-to-JTAG");
		s = swd_seq_swd_to_jtag;
		s_len = swd_seq_swd_to_jtag_len;
		break;
	case SWD_TO_DORMANT:
		LOG_DEBUG("SWD-to-DORMANT");
		s = swd_seq_swd_to_dormant;
		s_len = swd_seq_swd_to_dormant_len;
		break;
	case DORMANT_TO_SWD:
		LOG_DEBUG("DORMANT-to-SWD");
		s = swd_seq_dormant_to_swd;
		s_len = swd_seq_dormant_to_swd_len;
		break;
	case DORMANT_TO_JTAG:
		LOG_DEBUG("DORMANT-to-JTAG");
		s = swd_seq_dormant_to_jtag;
		s_len = swd_seq_dormant_to_jtag_len;
		break;
	default:
		LOG_ERROR("Sequence %d not supported", seq);
		return ERROR_FAIL;
	}

	retval = cmsis_dap_cmd_dap_swj_sequence(s_len, s);
	if (retval != ERROR_OK)
		return retval;

	/* Atmel EDBG needs renew clock setting after SWJ_Sequence
	 * otherwise default frequency is used */
	return cmsis_dap_cmd_dap_swj_clock(adapter_get_speed_khz());
}

static int cmsis_dap_swd_open(void)
{
	if (!(cmsis_dap_handle->caps & INFO_CAPS_SWD)) {
		LOG_ERROR("CMSIS-DAP: SWD not supported");
		return ERROR_JTAG_DEVICE_ERROR;
	}

	int retval = cmsis_dap_cmd_dap_connect(CONNECT_SWD);
	if (retval != ERROR_OK)
		return retval;

	/* Add more setup here.??... */

	LOG_INFO("CMSIS-DAP: Interface Initialised (SWD)");
	return ERROR_OK;
}

static int cmsis_dap_init(void)
{
	uint8_t *data;
	asdp_transport_error = false;
	asdp_identified = asdp_connected = false;
	asdp_max_read_words = 0;
	asdp_max_write_words = 0;

	if (andes_sdp && swd_mode) {
		LOG_ERROR("Andes SDP requires 'transport select jtag'");
		return ERROR_JTAG_NOT_IMPLEMENTED;
	}
	int retval = cmsis_dap_open();
	if (retval != ERROR_OK)
		return retval;

	cmsis_dap_flush_read(cmsis_dap_handle);

	retval = cmsis_dap_get_caps_info();
	if (retval != ERROR_OK)
		goto init_err;

	retval = cmsis_dap_get_version_info();
	if (retval != ERROR_OK)
		goto init_err;

	retval = cmsis_dap_get_serial_info();
	if (retval != ERROR_OK)
		goto init_err;

	if (!andes_sdp && swd_mode) {
		retval = cmsis_dap_swd_open();
		if (retval != ERROR_OK)
			return retval;
	} else if (!andes_sdp) {
		/* Connect in JTAG mode */
		if (!(cmsis_dap_handle->caps & INFO_CAPS_JTAG)) {
			LOG_ERROR("CMSIS-DAP: JTAG not supported");
			return ERROR_JTAG_DEVICE_ERROR;
		}

		retval = cmsis_dap_cmd_dap_connect(CONNECT_JTAG);
		if (retval != ERROR_OK)
			return retval;

		LOG_INFO("CMSIS-DAP: Interface Initialised (JTAG)");
	}

	/* Be conservative and suppress submitting multiple HID requests
	 * until we get packet count info from the adaptor */
	cmsis_dap_handle->packet_count = 1;

	/* INFO_ID_PKT_SZ - short */
	retval = cmsis_dap_cmd_dap_info(INFO_ID_PKT_SZ, &data);
	if (retval != ERROR_OK)
		goto init_err;

	if (data[0] == 2) {  /* short */
		uint16_t pkt_sz = data[1] + (data[2] << 8);
		if (pkt_sz != cmsis_dap_handle->packet_size) {
			cmsis_dap_handle->backend->packet_buffer_free(cmsis_dap_handle);
			retval = cmsis_dap_handle->backend->packet_buffer_alloc(cmsis_dap_handle, pkt_sz);
			if (retval != ERROR_OK)
				goto init_err;

			LOG_DEBUG("CMSIS-DAP: Packet Size = %" PRIu16, pkt_sz);
		}
	}

	/* Maximal number of transfers which fit to one packet:
	 * Limited by response size: 3 bytes of response header + 4 per read
	 * Plus writes to full command size: 3 bytes cmd header + 1 per read + 5 per write */
	if (andes_sdp && cmsis_dap_handle->packet_usable_size < 20) {
		LOG_ERROR("ASDP packet size is too small");
		retval = ERROR_JTAG_DEVICE_ERROR;
		goto init_err;
	}
	tfer_max_command_size = cmsis_dap_handle->packet_usable_size;
	tfer_max_response_size = cmsis_dap_handle->packet_usable_size;
	unsigned int max_reads = tfer_max_response_size / 4;
	pending_queue_len = max_reads + (tfer_max_command_size - max_reads) / 5;
	cmsis_dap_handle->write_count = 0;
	cmsis_dap_handle->read_count = 0;

	/* INFO_ID_PKT_CNT - byte */
	retval = cmsis_dap_cmd_dap_info(INFO_ID_PKT_CNT, &data);
	if (retval != ERROR_OK)
		goto init_err;

	if (data[0] == 1) { /* byte */
		unsigned int pkt_cnt = data[1];
		if (pkt_cnt > 1)
			cmsis_dap_handle->packet_count = MIN(andes_sdp ? MAX_PENDING_REQUESTS : 4, pkt_cnt);

		LOG_DEBUG("CMSIS-DAP: Packet Count = %u", pkt_cnt);
	}

	LOG_DEBUG("Allocating FIFO for %u pending packets", cmsis_dap_handle->packet_count);
	for (unsigned int i = 0; i < cmsis_dap_handle->packet_count; i++) {
		cmsis_dap_handle->pending_fifo[i].transfers = malloc(pending_queue_len
									 * sizeof(struct pending_transfer_result));
		if (!cmsis_dap_handle->pending_fifo[i].transfers) {
			LOG_ERROR("Unable to allocate memory for CMSIS-DAP queue");
			retval = ERROR_FAIL;
			goto init_err;
		}
	}
	if (andes_sdp) {
		retval = cmsis_dap_asdp_connect();
		if (retval != ERROR_OK)
			goto init_err;
	}

	/* Intentionally not checked for error, just logs an info message
	 * not vital for further debugging */
	if (!andes_sdp)
		(void)cmsis_dap_get_status();

	/* Now try to connect to the target
	 * TODO: This is all SWD only @ present */
	retval = andes_sdp ? ERROR_OK :
		cmsis_dap_cmd_dap_swj_clock(adapter_get_speed_khz());
	if (retval != ERROR_OK)
		goto init_err;

	/* Ask CMSIS-DAP to automatically retry on receiving WAIT for
	 * up to 64 times. This must be changed to 0 if sticky
	 * overrun detection is enabled. */
	retval = andes_sdp ? ERROR_OK : cmsis_dap_cmd_dap_tfer_configure(0, 64, 0);
	if (retval != ERROR_OK)
		goto init_err;

	if (swd_mode) {
		/* Data Phase (bit 2) must be set to 1 if sticky overrun
		 * detection is enabled */
		retval = cmsis_dap_cmd_dap_swd_configure(0);	/* 1 TRN, no Data Phase */
		if (retval != ERROR_OK)
			goto init_err;
	}
	/* Both LEDs on */
	/* Intentionally not checked for error, debugging will work
	 * without LEDs */
	(void)cmsis_dap_cmd_dap_led(LED_ID_CONNECT, LED_ON);
	(void)cmsis_dap_cmd_dap_led(LED_ID_RUN, LED_ON);

	/* support connecting with srst asserted */
	enum reset_types jtag_reset_config = jtag_get_reset_config();

	if (jtag_reset_config & RESET_CNCT_UNDER_SRST) {
		if (andes_sdp) {
			LOG_ERROR("ASDP does not support connecting under system reset");
			retval = ERROR_JTAG_NOT_IMPLEMENTED;
			goto init_err;
		}
		if (jtag_reset_config & RESET_SRST_NO_GATING) {
			retval = cmsis_dap_cmd_dap_swj_pins(0, SWJ_PIN_SRST, 0, NULL);
			if (retval != ERROR_OK)
				goto init_err;
			LOG_INFO("Connecting under reset");
		}
	}
	LOG_INFO("CMSIS-DAP: Interface ready");
	return ERROR_OK;

init_err:
	cmsis_dap_quit();
	return retval;
}

static int cmsis_dap_swd_init(void)
{
	swd_mode = true;
	return ERROR_OK;
}

static int cmsis_dap_quit(void)
{
	if (!cmsis_dap_handle)
		return ERROR_OK;
	int retval = ERROR_OK;
	if (andes_sdp) {
		if (asdp_identified && !asdp_transport_error) {
			retval = cmsis_dap_asdp_rate(0);
		}
		asdp_connected = false;
		asdp_identified = false;
		asdp_actual_hz = 0;
		asdp_max_read_words = 0;
		asdp_max_write_words = 0;
	} else {
		cmsis_dap_cmd_dap_disconnect();
	}

	/* Both LEDs off */
	if (!asdp_transport_error && retval == ERROR_OK) {
		cmsis_dap_cmd_dap_led(LED_ID_RUN, LED_OFF);
		cmsis_dap_cmd_dap_led(LED_ID_CONNECT, LED_OFF);
	}

	cmsis_dap_close(cmsis_dap_handle);

	return retval;
}

static int cmsis_dap_reset(int trst, int srst)
{
	if (andes_sdp) {
		if (trst > 0 || srst > 0) {
			LOG_ERROR("ASDP has no TRST/SRST pin operation; use reset_config none");
			return ERROR_JTAG_NOT_IMPLEMENTED;
		}
		return ERROR_OK;
	}
	/* Set both TRST and SRST even if they're not enabled as
	 * there's no way to tristate them */

	output_pins = 0;
	if (!srst)
		output_pins |= SWJ_PIN_SRST;
	if (!trst)
		output_pins |= SWJ_PIN_TRST;

	int retval = cmsis_dap_cmd_dap_swj_pins(output_pins,
			SWJ_PIN_TRST | SWJ_PIN_SRST, 0, NULL);
	if (retval != ERROR_OK)
		LOG_ERROR("CMSIS-DAP: Interface reset failed");
	return retval;
}

static void cmsis_dap_execute_sleep(struct jtag_command *cmd)
{
#if 0
	int retval = cmsis_dap_cmd_dap_delay(cmd->cmd.sleep->us);
	if (retval != ERROR_OK)
#endif
		jtag_sleep(cmd->cmd.sleep->us);
}

/* Set TMS high for five TCK clocks, to move the TAP to the Test-Logic-Reset state */
static int cmsis_dap_execute_tlr_reset(struct jtag_command *cmd)
{
	LOG_DEBUG("cmsis-dap JTAG TLR_RESET");
	uint8_t seq = 0xff;

	int retval = cmsis_dap_cmd_dap_swj_sequence(8, &seq);
	if (retval == ERROR_OK)
		tap_set_state(TAP_RESET);
	return retval;
}

#ifdef SPRINT_BINARY
static void sprint_binary(char *s, const uint8_t *buf, unsigned int offset, unsigned int len)
{
	if (!len)
		return;

	/*
	buf = { 0x18 } len=5 should result in: 11000
	buf = { 0xff 0x18 } len=13 should result in: 11111111 11000
	buf = { 0xc0 0x18 } offset=3 len=10 should result in: 11000 11000
		i=3 there means i/8 = 0 so c = 0xFF, and
	*/
	for (unsigned int i = offset; i < offset + len; ++i) {
		uint8_t c = buf[i / 8], mask = 1 << (i % 8);
		if ((i != offset) && !(i % 8))
			putchar(' ');
		*s++ = (c & mask) ? '1' : '0';
	}
	*s = 0;
}
#endif

#ifdef CMSIS_DAP_JTAG_DEBUG
static void debug_parse_cmsis_buf(const uint8_t *cmd, int cmdlen)
{
	/* cmd is a usb packet to go to the cmsis-dap interface */
	printf("cmsis-dap buffer (%d b): ", cmdlen);
	for (int i = 0; i < cmdlen; ++i)
		printf(" %02x", cmd[i]);
	printf("\n");
	switch (cmd[0]) {
	case CMD_DAP_JTAG_SEQ: {
		printf("cmsis-dap jtag sequence command %02x (n=%d)\n", cmd[0], cmd[1]);
		/*
		 * #1 = number of sequences
		 * #2 = sequence info 1
		 * #3...4+n_bytes-1 = sequence 1
		 * #4+n_bytes = sequence info 2
		 * #5+n_bytes = sequence 2 (single bit)
		 */
		int pos = 2;
		for (int seq = 0; seq < cmd[1]; ++seq) {
			uint8_t info = cmd[pos++];
			int len = info & DAP_JTAG_SEQ_TCK;
			if (len == 0)
				len = 64;
			printf("  sequence %d starting %d: info %02x (len=%d tms=%d read_tdo=%d): ",
				seq, pos, info, len, info & DAP_JTAG_SEQ_TMS, info & DAP_JTAG_SEQ_TDO);
			for (int i = 0; i < DIV_ROUND_UP(len, 8); ++i)
				printf(" %02x", cmd[pos + i]);
			pos += DIV_ROUND_UP(len, 8);
			printf("\n");
		}
		if (pos != cmdlen) {
			printf("BUFFER LENGTH MISMATCH looks like %d but %d specified", pos, cmdlen);
			exit(-1);
		}

		break;
	}
	default:
		LOG_DEBUG("unknown cmsis-dap command %02x", cmd[1]);
		break;
	}
}
#endif

static void cmsis_dap_clear_jtag_queue(void)
{
	queued_seq_count = 0;
	queued_seq_buf_end = 0;
	queued_seq_tdo_ptr = 0;
	queued_logical_clocks = 0;
	pending_scan_result_count = 0;
}

static int cmsis_dap_flush(void)
{
	if (!queued_seq_count)
		return ERROR_OK;

	LOG_DEBUG_IO("Flushing %d queued sequences (%d bytes) with %d pending scan results to capture",
		queued_seq_count, queued_seq_buf_end, pending_scan_result_count);

	/* prepare CMSIS-DAP packet */
	uint8_t *command = cmsis_dap_handle->command;
	command[0] = andes_sdp ? asdp_jtag_id : CMD_DAP_JTAG_SEQ;
	command[1] = queued_seq_count;
	memcpy(&command[2], queued_seq_buf, queued_seq_buf_end);

#ifdef CMSIS_DAP_JTAG_DEBUG
	debug_parse_cmsis_buf(command, queued_seq_buf_end + 2);
#endif

	/* send command to USB device */
	int retval = andes_sdp ?
		cmsis_dap_asdp_xfer(queued_seq_buf_end + 2, 2 + queued_seq_tdo_ptr,
			queued_logical_clocks) :
		cmsis_dap_xfer(cmsis_dap_handle, queued_seq_buf_end + 2, 2);

	uint8_t *resp = cmsis_dap_handle->response;
	if (retval != ERROR_OK || resp[1] != DAP_OK) {
		LOG_ERROR("CMSIS-DAP command CMD_DAP_JTAG_SEQ failed.");
		if (retval == ERROR_OK)
			retval = ERROR_JTAG_DEVICE_ERROR;

		goto err;
	}

#ifdef CMSIS_DAP_JTAG_DEBUG
	LOG_DEBUG_IO("USB response buf:");
	for (int c = 0; c < queued_seq_buf_end + 3; ++c)
		printf("%02X ", resp[c]);
	printf("\n");
#endif

	/* copy scan results into client buffers */
	unsigned int resp_size = cmsis_dap_handle->response_size;
	for (int i = 0; i < pending_scan_result_count; ++i) {
		struct pending_scan_result *scan = &pending_scan_results[i];
		LOG_DEBUG_IO("Copying pending_scan_result %d/%d: %d bits from byte %d -> buffer + %d bits",
			i, pending_scan_result_count, scan->length,
			2 + scan->first, scan->buffer_offset);

		unsigned int scan_bytes = DIV_ROUND_UP(scan->length, 8);
		if (2 + scan->first + scan_bytes > resp_size) {
			LOG_ERROR("CMSIS-DAP too short response: expected at least %u, got %u",
					  2 + scan->first + scan_bytes, resp_size);
			retval = ERROR_JTAG_DEVICE_ERROR;
			break;
		}
#ifdef CMSIS_DAP_JTAG_DEBUG
		for (uint32_t b = 0; b < scan_bytes; ++b)
			printf("%02X ", resp[2+scan->first+b]);
		printf("\n");
#endif
		bit_copy(scan->buffer, scan->buffer_offset, &resp[2 + scan->first], 0, scan->length);
	}

err:
	/* reset */
	cmsis_dap_clear_jtag_queue();

	return retval;
}

/* queue a sequence of bits to clock out TDI / in TDO, executing if the buffer is full.
 *
 * sequence=NULL means clock out zeros on TDI
 * tdo_buffer=NULL means don't capture TDO
 */
static int cmsis_dap_add_jtag_sequence(unsigned int s_len, const uint8_t *sequence,
					unsigned int s_offset, bool tms,
					uint8_t *tdo_buffer, unsigned int tdo_buffer_offset)
{
	int retval;
	LOG_DEBUG_IO("[at %d] %u bits, tms %s, seq offset %u, tdo buf %p, tdo offset %u",
		queued_seq_buf_end,
		s_len, tms ? "HIGH" : "LOW", s_offset, tdo_buffer, tdo_buffer_offset);

	if (s_len == 0)
		return ERROR_OK;

	if (s_len > 64) {
		LOG_DEBUG_IO("START JTAG SEQ SPLIT");
		for (unsigned int offset = 0; offset < s_len; offset += 64) {
			unsigned int len = s_len - offset;
			if (len > 64)
				len = 64;
			LOG_DEBUG_IO("Splitting long jtag sequence: %u-bit chunk starting at offset %u", len, offset);
			retval = cmsis_dap_add_jtag_sequence(len,
						sequence,
						s_offset + offset,
						tms,
						tdo_buffer,
						!tdo_buffer ? 0 : (tdo_buffer_offset + offset)
						);
			if (retval != ERROR_OK)
				return retval;
		}
		LOG_DEBUG_IO("END JTAG SEQ SPLIT");
		return ERROR_OK;
	}

	unsigned int cmd_len = 1 + DIV_ROUND_UP(s_len, 8);
	unsigned int queue_limit = QUEUED_SEQ_BUF_LEN;
	if (andes_sdp)
		queue_limit = MIN(queue_limit, sizeof(queued_seq_buf));
	if (queued_seq_count >= 255 || queued_seq_buf_end + cmd_len > queue_limit) {
		/* empty out the buffer */
		retval = cmsis_dap_flush();
		if (retval != ERROR_OK)
			return retval;
	}

	++queued_seq_count;
	queued_logical_clocks += s_len;

	/* control byte */
	queued_seq_buf[queued_seq_buf_end] =
		(tms ? DAP_JTAG_SEQ_TMS : 0) |
		(tdo_buffer ? DAP_JTAG_SEQ_TDO : 0) |
		(s_len == 64 ? 0 : s_len);

	if (sequence)
		bit_copy(&queued_seq_buf[queued_seq_buf_end + 1], 0, sequence, s_offset, s_len);
	else
		memset(&queued_seq_buf[queued_seq_buf_end + 1], 0, DIV_ROUND_UP(s_len, 8));

	queued_seq_buf_end += cmd_len;

	if (tdo_buffer) {
		struct pending_scan_result *scan = &pending_scan_results[pending_scan_result_count++];
		scan->first = queued_seq_tdo_ptr;
		queued_seq_tdo_ptr += DIV_ROUND_UP(s_len, 8);
		scan->length = s_len;
		scan->buffer = tdo_buffer;
		scan->buffer_offset = tdo_buffer_offset;
	}

	return ERROR_OK;
}

/* queue a sequence of bits to clock out TMS, executing if the buffer is full */
static int cmsis_dap_add_tms_sequence(const uint8_t *sequence, int s_len)
{
	LOG_DEBUG_IO("%d bits: %02X", s_len, *sequence);
	/* we use a series of CMD_DAP_JTAG_SEQ commands to toggle TMS,
	   because even though it seems ridiculously inefficient, it
	   allows us to combine TMS and scan sequences into the same
	   USB packet. */
	for (int i = 0; i < s_len;) {
		bool bit = (sequence[i / 8] & (1 << (i % 8))) != 0;
		int run = 1;
		while (i + run < s_len &&
				((sequence[(i + run) / 8] & (1 << ((i + run) % 8))) != 0) == bit)
			run++;
		int retval = cmsis_dap_add_jtag_sequence(run, NULL, 0, bit, NULL, 0);
		if (retval != ERROR_OK)
			return retval;
		i += run;
	}

	return ERROR_OK;
}

/* Move to the end state by queuing a sequence to clock into TMS */
static int cmsis_dap_state_move(void)
{
	uint8_t tms_scan = tap_get_tms_path(tap_get_state(), tap_get_end_state());
	uint8_t tms_scan_bits = tap_get_tms_path_len(tap_get_state(), tap_get_end_state());

	LOG_DEBUG_IO("state move from %s to %s: %d clocks, %02X on tms",
		tap_state_name(tap_get_state()), tap_state_name(tap_get_end_state()),
		tms_scan_bits, tms_scan);
	int retval = cmsis_dap_add_tms_sequence(&tms_scan, tms_scan_bits);
	if (retval != ERROR_OK)
		return retval;

	tap_set_state(tap_get_end_state());
	return ERROR_OK;
}


/* Execute a JTAG scan operation by queueing TMS and TDI/TDO sequences */
static int cmsis_dap_execute_scan(struct jtag_command *cmd)
{
	LOG_DEBUG_IO("%s type:%d", cmd->cmd.scan->ir_scan ? "IRSCAN" : "DRSCAN",
		jtag_scan_type(cmd->cmd.scan));

	/* Make sure there are no trailing fields with num_bits == 0, or the logic below will fail. */
	while (cmd->cmd.scan->num_fields > 0
			&& cmd->cmd.scan->fields[cmd->cmd.scan->num_fields - 1].num_bits == 0) {
		cmd->cmd.scan->num_fields--;
		LOG_DEBUG("discarding trailing empty field");
	}

	if (!cmd->cmd.scan->num_fields) {
		LOG_DEBUG("empty scan, doing nothing");
		return ERROR_OK;
	}

	int retval;
	if (cmd->cmd.scan->ir_scan) {
		if (tap_get_state() != TAP_IRSHIFT) {
			retval = tap_set_end_state_stable(TAP_IRSHIFT);
			if (retval != ERROR_OK)
				return retval;

			retval = cmsis_dap_state_move();
			if (retval != ERROR_OK)
				return retval;
		}
	} else {
		if (tap_get_state() != TAP_DRSHIFT) {
			retval = tap_set_end_state_stable(TAP_DRSHIFT);
			if (retval != ERROR_OK)
				return retval;

			retval = cmsis_dap_state_move();
			if (retval != ERROR_OK)
				return retval;
		}
	}

	retval = tap_set_end_state_stable(cmd->cmd.scan->end_state);
	if (retval != ERROR_OK)
		return retval;

	struct scan_field *field = cmd->cmd.scan->fields;
	unsigned int scan_size = 0;

	for (unsigned int i = 0; i < cmd->cmd.scan->num_fields; i++, field++) {
		scan_size += field->num_bits;
		LOG_DEBUG_IO("%s%s field %u/%u %u bits",
			field->in_value ? "in" : "",
			field->out_value ? "out" : "",
			i,
			cmd->cmd.scan->num_fields,
			field->num_bits);

		if (i == cmd->cmd.scan->num_fields - 1 && tap_get_state() != tap_get_end_state()) {
			LOG_DEBUG_IO("Last field and have to move out of SHIFT state");
			/* Last field, and we're leaving IRSHIFT/DRSHIFT. Clock last bit during tap
			 * movement. This last field can't have length zero, it was checked above. */
			retval = cmsis_dap_add_jtag_sequence(field->num_bits - 1, /* number of bits to clock */
						field->out_value, /* output sequence */
						0, /* output offset */
						false, /* TMS low */
						field->in_value,
						0);
			if (retval != ERROR_OK)
				return retval;

			/* Clock the last bit out, with TMS high */
			uint8_t last_bit = 0;
			if (field->out_value)
				bit_copy(&last_bit, 0, field->out_value, field->num_bits - 1, 1);
			retval = cmsis_dap_add_jtag_sequence(1,
						&last_bit,
						0,
						true,
						field->in_value,
						field->num_bits - 1);
			if (retval != ERROR_OK)
				return retval;

			tap_set_state(tap_state_transition(tap_get_state(), 1));

			/* Now clock one more cycle, with TMS low, to get us into a PAUSE state */
			retval = cmsis_dap_add_jtag_sequence(1,
						&last_bit,
						0,
						false,
						NULL,
						0);
			if (retval != ERROR_OK)
				return retval;

			tap_set_state(tap_state_transition(tap_get_state(), 0));
		} else {
			LOG_DEBUG_IO("Internal field, staying in SHIFT state afterwards");
			/* Clocking part of a sequence into DR or IR with TMS=0,
			   leaving TMS=0 at the end so we can continue later */
			retval = cmsis_dap_add_jtag_sequence(field->num_bits,
						field->out_value,
						0,
						false,
						field->in_value,
						0);
			if (retval != ERROR_OK)
				return retval;
		}
	}

	if (tap_get_state() != tap_get_end_state()) {
		retval = tap_set_end_state_stable(tap_get_end_state());
		if (retval != ERROR_OK)
			return retval;

		retval = cmsis_dap_state_move();
		if (retval != ERROR_OK)
			return retval;
	}

	LOG_DEBUG_IO("%s scan, %i bits, end in %s",
		(cmd->cmd.scan->ir_scan) ? "IR" : "DR", scan_size,
		tap_state_name(tap_get_end_state()));

	return ERROR_OK;
}

static int cmsis_dap_pathmove(int num_states, enum tap_state *path)
{
	uint8_t tms0 = 0x00;
	uint8_t tms1 = 0xff;

	for (int i = 0; i < num_states; i++) {
		int retval;
		if (path[i] == tap_state_transition(tap_get_state(), false)) {
			retval = cmsis_dap_add_tms_sequence(&tms0, 1);
		} else if (path[i] == tap_state_transition(tap_get_state(), true)) {
			retval = cmsis_dap_add_tms_sequence(&tms1, 1);
		} else {
			LOG_ERROR("BUG: %s -> %s isn't a valid TAP transition.",
				  tap_state_name(tap_get_state()), tap_state_name(path[i]));
			return ERROR_JTAG_TRANSITION_INVALID;
		}
		if (retval != ERROR_OK)
			return retval;

		tap_set_state(path[i]);
	}

	return tap_set_end_state_stable(tap_get_state());
}

static int cmsis_dap_execute_pathmove(struct jtag_command *cmd)
{
	LOG_DEBUG_IO("pathmove: %i states, end in %i",
		      cmd->cmd.pathmove->num_states,
	       cmd->cmd.pathmove->path[cmd->cmd.pathmove->num_states - 1]);

	return cmsis_dap_pathmove(cmd->cmd.pathmove->num_states, cmd->cmd.pathmove->path);
}

static int cmsis_dap_stableclocks(unsigned int num_cycles)
{
	bool tms = tap_get_state() == TAP_RESET;
	/* Long runs are split into 64-clock records by cmsis_dap_add_jtag_sequence(). */
	return cmsis_dap_add_jtag_sequence(num_cycles, NULL, 0, tms, NULL, 0);
}

static int cmsis_dap_runtest(unsigned int num_cycles)
{
	int retval;
	enum tap_state saved_end_state = tap_get_end_state();

	/* Only do a state_move when we're not already in IDLE. */
	if (tap_get_state() != TAP_IDLE) {
		retval = tap_set_end_state_stable(TAP_IDLE);
		if (retval != ERROR_OK)
			return retval;

		retval = cmsis_dap_state_move();
		if (retval != ERROR_OK)
			return retval;
	}
	retval = cmsis_dap_stableclocks(num_cycles);
	if (retval != ERROR_OK)
		return retval;

	/* Finish in end_state. */
	retval = tap_set_end_state_stable(saved_end_state);
	if (retval != ERROR_OK)
		return retval;

	if (tap_get_state() != tap_get_end_state()) {
		retval = cmsis_dap_state_move();
		if (retval != ERROR_OK)
			return retval;
	}

	return ERROR_OK;
}

static int cmsis_dap_execute_runtest(struct jtag_command *cmd)
{
	LOG_DEBUG_IO("runtest %u cycles, end in %i", cmd->cmd.runtest->num_cycles,
		      cmd->cmd.runtest->end_state);

	int retval = tap_set_end_state_stable(cmd->cmd.runtest->end_state);
	if (retval != ERROR_OK)
		return retval;

	return cmsis_dap_runtest(cmd->cmd.runtest->num_cycles);
}

static int cmsis_dap_execute_stableclocks(struct jtag_command *cmd)
{
	LOG_DEBUG_IO("stableclocks %u cycles", cmd->cmd.runtest->num_cycles);
	return cmsis_dap_stableclocks(cmd->cmd.runtest->num_cycles);
}

static int cmsis_dap_execute_tms(struct jtag_command *cmd)
{
	LOG_DEBUG_IO("TMS: %u bits", cmd->cmd.tms->num_bits);
	int retval = cmsis_dap_cmd_dap_swj_sequence(cmd->cmd.tms->num_bits, cmd->cmd.tms->bits);
	if (andes_sdp && retval == ERROR_OK) {
		for (unsigned int i = 0; i < cmd->cmd.tms->num_bits; i++)
			tap_set_state(tap_state_transition(tap_get_state(),
				(cmd->cmd.tms->bits[i / 8] >> (i % 8)) & 1));
	}
	return retval;
}

/* TODO: Is there need to call cmsis_dap_flush() for the JTAG_PATHMOVE,
 * JTAG_RUNTEST, JTAG_STABLECLOCKS? */
static int cmsis_dap_execute_command(struct jtag_command *cmd)
{
	int retval;

	switch (cmd->type) {
	case JTAG_SLEEP:
		retval = cmsis_dap_flush();
		if (retval != ERROR_OK)
			return retval;

		cmsis_dap_execute_sleep(cmd);
		return ERROR_OK;
	case JTAG_TLR_RESET:
		retval = cmsis_dap_flush();
		if (retval != ERROR_OK)
			return retval;

		return cmsis_dap_execute_tlr_reset(cmd);
	case JTAG_SCAN:
		return cmsis_dap_execute_scan(cmd);
	case JTAG_PATHMOVE:
		return cmsis_dap_execute_pathmove(cmd);
	case JTAG_RUNTEST:
		return cmsis_dap_execute_runtest(cmd);
	case JTAG_STABLECLOCKS:
		return cmsis_dap_execute_stableclocks(cmd);
	case JTAG_TMS:
		if (andes_sdp) {
			retval = cmsis_dap_flush();
			if (retval != ERROR_OK)
				return retval;
		}
		return cmsis_dap_execute_tms(cmd);
	default:
		LOG_ERROR("BUG: unknown JTAG command type 0x%X encountered", cmd->type);
		return ERROR_JTAG_QUEUE_FAILED;
	}
}

static int cmsis_dap_execute_queue(struct jtag_command *cmd_queue)
{
	if (andes_sdp && !asdp_connected) {
		LOG_ERROR("ASDP state is unknown; reinitialize the adapter");
		cmsis_dap_clear_jtag_queue();
		return ERROR_JTAG_DEVICE_ERROR;
	}
	struct jtag_command *cmd = cmd_queue;
	int retval = ERROR_OK;

	while (cmd) {
		retval = cmsis_dap_execute_command(cmd);
		if (retval != ERROR_OK)
			break;

		cmd = cmd->next;
	}

	if (andes_sdp && retval != ERROR_OK) {
		cmsis_dap_clear_jtag_queue();
		asdp_connected = false;
		return retval;
	}

	// flush regardles of error
	int retval2 = cmsis_dap_flush();

	if (retval != ERROR_OK)
		return retval;
	return retval2;
}

static int cmsis_dap_speed(int speed)
{
	if (speed == 0) {
		LOG_ERROR("RTCK not supported. Set nonzero \"adapter speed\".");
		return ERROR_JTAG_NOT_IMPLEMENTED;
	}

	if (andes_sdp) {
		if (!asdp_connected) {
			LOG_ERROR("ASDP state is unknown; reinitialize the adapter");
			return ERROR_JTAG_DEVICE_ERROR;
		}
		int retval = cmsis_dap_flush();
		if (retval != ERROR_OK)
			return retval;
		return cmsis_dap_asdp_rate(speed);
	}
	return cmsis_dap_cmd_dap_swj_clock(speed);
}

static int cmsis_dap_speed_div(int speed, int *khz)
{
	if (andes_sdp && asdp_actual_hz)
		*khz = asdp_actual_hz / 1000 + (asdp_actual_hz % 1000 != 0);
	else
		*khz = speed;
	return ERROR_OK;
}

static int cmsis_dap_khz(int khz, int *jtag_speed)
{
	*jtag_speed = khz;
	return ERROR_OK;
}

static bool calculate_swo_prescaler(unsigned int traceclkin_freq,
		uint32_t trace_freq, uint16_t *prescaler)
{
	unsigned int presc = (traceclkin_freq + trace_freq / 2) / trace_freq;
	if (presc == 0 || presc > TPIU_ACPR_MAX_SWOSCALER + 1)
		return false;

	/* Probe's UART speed must be within 3% of the TPIU's SWO baud rate. */
	unsigned int max_deviation = (traceclkin_freq * 3) / 100;
	if (presc * trace_freq < traceclkin_freq - max_deviation ||
	    presc * trace_freq > traceclkin_freq + max_deviation)
		return false;

	*prescaler = presc;

	return true;
}

/**
 * @see adapter_driver::config_trace
 */
static int cmsis_dap_config_trace(
				bool trace_enabled,
				enum tpiu_pin_protocol pin_protocol,
				uint32_t port_size,
				unsigned int *swo_freq,
				unsigned int traceclkin_hz,
				uint16_t *swo_prescaler)
{
	int retval;

	if (!trace_enabled) {
		if (cmsis_dap_handle->trace_enabled) {
			retval = cmsis_dap_cmd_dap_swo_control(DAP_SWO_CONTROL_STOP);
			if (retval != ERROR_OK) {
				LOG_ERROR("Failed to disable the SWO-trace.");
				return retval;
			}
		}
		cmsis_dap_handle->trace_enabled = false;
		LOG_INFO("SWO-trace disabled.");
		return ERROR_OK;
	}

	if (!(cmsis_dap_handle->caps & INFO_CAPS_SWO_UART) &&
	    !(cmsis_dap_handle->caps & INFO_CAPS_SWO_MANCHESTER)) {
		LOG_ERROR("SWO-trace is not supported by the device.");
		return ERROR_FAIL;
	}

	uint8_t swo_mode;
	if (pin_protocol == TPIU_PIN_PROTOCOL_ASYNC_UART &&
	   (cmsis_dap_handle->caps & INFO_CAPS_SWO_UART)) {
		swo_mode = DAP_SWO_MODE_UART;
	} else if (pin_protocol == TPIU_PIN_PROTOCOL_ASYNC_MANCHESTER &&
		  (cmsis_dap_handle->caps & INFO_CAPS_SWO_MANCHESTER)) {
		swo_mode = DAP_SWO_MODE_MANCHESTER;
	} else {
		LOG_ERROR("Selected pin protocol is not supported.");
		return ERROR_FAIL;
	}

	if (*swo_freq == 0) {
		LOG_INFO("SWO-trace frequency autodetection not implemented.");
		return ERROR_FAIL;
	}

	retval = cmsis_dap_cmd_dap_swo_control(DAP_SWO_CONTROL_STOP);
	if (retval != ERROR_OK)
		return retval;

	cmsis_dap_handle->trace_enabled = false;

	retval = cmsis_dap_get_swo_buf_sz(&cmsis_dap_handle->swo_buf_sz);
	if (retval != ERROR_OK)
		return retval;

	retval = cmsis_dap_cmd_dap_swo_transport(DAP_SWO_TRANSPORT_DATA);
	if (retval != ERROR_OK)
		return retval;

	retval = cmsis_dap_cmd_dap_swo_mode(swo_mode);
	if (retval != ERROR_OK)
		return retval;

	retval = cmsis_dap_cmd_dap_swo_baudrate(*swo_freq, swo_freq);
	if (retval != ERROR_OK)
		return retval;

	if (!calculate_swo_prescaler(traceclkin_hz, *swo_freq,
			swo_prescaler)) {
		LOG_ERROR("SWO frequency is not suitable. Please choose a "
			"different frequency or use auto-detection.");
		return ERROR_FAIL;
	}

	LOG_INFO("SWO frequency: %u Hz.", *swo_freq);
	LOG_INFO("SWO prescaler: %u.", *swo_prescaler);

	retval = cmsis_dap_cmd_dap_swo_control(DAP_SWO_CONTROL_START);
	if (retval != ERROR_OK)
		return retval;

	cmsis_dap_handle->trace_enabled = true;

	return ERROR_OK;
}

/**
 * @see adapter_driver::poll_trace
 */
static int cmsis_dap_poll_trace(uint8_t *buf, size_t *size)
{
	uint8_t trace_status;
	size_t trace_count;

	if (!cmsis_dap_handle->trace_enabled) {
		*size = 0;
		return ERROR_OK;
	}

	int retval = cmsis_dap_cmd_dap_swo_status(&trace_status, &trace_count);
	if (retval != ERROR_OK)
		return retval;
	if ((trace_status & DAP_SWO_STATUS_CAPTURE_MASK) != DAP_SWO_STATUS_CAPTURE_ACTIVE)
		return ERROR_FAIL;

	*size = trace_count < *size ? trace_count : *size;
	size_t read_so_far = 0;
	do {
		size_t rb = 0;
		uint32_t packet_size = cmsis_dap_handle->packet_size - 4 /*data-reply*/;
		uint32_t remaining = *size - read_so_far;
		if (remaining < packet_size)
			packet_size = remaining;
		retval = cmsis_dap_cmd_dap_swo_data(
						packet_size,
						&trace_status,
						&rb,
						&buf[read_so_far]);
		if (retval != ERROR_OK)
			return retval;
		if ((trace_status & DAP_SWO_STATUS_CAPTURE_MASK) != DAP_SWO_STATUS_CAPTURE_ACTIVE)
			return ERROR_FAIL;

		read_so_far += rb;
	} while (read_so_far < *size);

	return ERROR_OK;
}

COMMAND_HANDLER(cmsis_dap_handle_info_command)
{
	if (andes_sdp) {
		command_print(CMD, "ASDP v1.0: physical clock %" PRIu32
			" Hz, probe maximum %" PRIu32 " Hz, %s",
			asdp_actual_hz, asdp_max_hz, asdp_connected ? "connected" : "state unknown");
		return ERROR_OK;
	}
	if (cmsis_dap_get_version_info() == ERROR_OK)
		cmsis_dap_get_status();

	return ERROR_OK;
}

COMMAND_HANDLER(cmsis_dap_handle_cmd_command)
{
	if (andes_sdp) {
		LOG_ERROR("Raw CMSIS-DAP commands are disabled in Andes SDP mode");
		return ERROR_JTAG_NOT_IMPLEMENTED;
	}
	uint8_t *command = cmsis_dap_handle->command;

	for (unsigned int i = 0; i < CMD_ARGC; i++)
		COMMAND_PARSE_NUMBER(u8, CMD_ARGV[i], command[i]);

	int retval = cmsis_dap_xfer(cmsis_dap_handle, CMD_ARGC, 1);

	if (retval != ERROR_OK) {
		LOG_ERROR("CMSIS-DAP command failed.");
		return ERROR_JTAG_DEVICE_ERROR;
	}

	uint8_t *resp = cmsis_dap_handle->response;
	LOG_INFO("Returned data %02" PRIx8 " %02" PRIx8 " %02" PRIx8 " %02" PRIx8,
		resp[1], resp[2], resp[3], resp[4]);

	return ERROR_OK;
}

COMMAND_HANDLER(cmsis_dap_handle_backend_command)
{
	if (CMD_ARGC != 1)
		return ERROR_COMMAND_SYNTAX_ERROR;

	if (strcmp(CMD_ARGV[0], "auto") == 0) {
		cmsis_dap_backend = -1; /* autoselect */
	} else {
		for (unsigned int i = 0; i < ARRAY_SIZE(cmsis_dap_backends); i++) {
			if (strcasecmp(cmsis_dap_backends[i]->name, CMD_ARGV[0]) == 0) {
				if (cmsis_dap_backends[i]->open) {
					cmsis_dap_backend = i;
					return ERROR_OK;
				}

				command_print(CMD, "Requested cmsis-dap backend %s is disabled by configure",
							  cmsis_dap_backends[i]->name);
				return ERROR_NOT_IMPLEMENTED;
			}
		}

		command_print(CMD, "invalid argument %s to cmsis-dap backend", CMD_ARGV[0]);
		return ERROR_COMMAND_ARGUMENT_INVALID;
	}

	return ERROR_OK;
}

COMMAND_HANDLER(cmsis_dap_handle_quirk_command)
{
	if (CMD_ARGC > 1)
		return ERROR_COMMAND_SYNTAX_ERROR;

	if (CMD_ARGC == 1) {
		COMMAND_PARSE_ENABLE(CMD_ARGV[0], cmsis_dap_quirk_mode);
		return ERROR_OK;
	}

	command_print(CMD, "%s", cmsis_dap_quirk_mode ? "enabled" : "disabled");

	return ERROR_OK;
}

COMMAND_HANDLER(cmsis_dap_handle_andes_sdp_command)
{
	if (CMD_ARGC > 1)
		return ERROR_COMMAND_SYNTAX_ERROR;
	if (CMD_ARGC)
		COMMAND_PARSE_ENABLE(CMD_ARGV[0], andes_sdp);
	else
		command_print(CMD, "%s", andes_sdp ? "enabled" : "disabled");
	return ERROR_OK;
}

static const struct command_registration cmsis_dap_subcommand_handlers[] = {
	{
		.name = "andes_sdp",
		.handler = &cmsis_dap_handle_andes_sdp_command,
		.mode = COMMAND_CONFIG,
		.help = "use ASDP v1.0 vendor commands instead of ordinary JTAG (default disabled)",
		.usage = "[enable | disable]",
	},
	{
		.name = "info",
		.handler = &cmsis_dap_handle_info_command,
		.mode = COMMAND_EXEC,
		.usage = "",
		.help = "show cmsis-dap info",
	},
	{
		.name = "cmd",
		.handler = &cmsis_dap_handle_cmd_command,
		.mode = COMMAND_EXEC,
		.usage = "",
		.help = "issue cmsis-dap command",
	},
	{
		.name = "backend",
		.handler = &cmsis_dap_handle_backend_command,
		.mode = COMMAND_CONFIG,
		.help = "set the communication backend (USB bulk, USB control, HID, or TCP).",
		.usage = "(auto | usb_bulk | usb_control | hid | tcp)",
	},
	{
		.name = "quirk",
		.handler = &cmsis_dap_handle_quirk_command,
		.mode = COMMAND_ANY,
		.help = "allow expensive workarounds of known adapter quirks.",
		.usage = "[enable | disable]",
	},
#if BUILD_CMSIS_DAP_USB
	{
		.name = "usb",
		.chain = cmsis_dap_usb_subcommand_handlers,
		.mode = COMMAND_ANY,
		.help = "USB bulk/control backend-specific commands",
		.usage = "<cmd>",
	},
#endif
#if BUILD_CMSIS_DAP_TCP
	{
		.name = "tcp",
		.chain = cmsis_dap_tcp_subcommand_handlers,
		.mode = COMMAND_ANY,
		.help = "TCP backend-specific commands",
		.usage = "<cmd>",
	},
#endif
	COMMAND_REGISTRATION_DONE
};


static const struct command_registration cmsis_dap_command_handlers[] = {
	{
		.name = "cmsis-dap",
		.mode = COMMAND_ANY,
		.help = "perform CMSIS-DAP management",
		.usage = "<cmd>",
		.chain = cmsis_dap_subcommand_handlers,
	},
	COMMAND_REGISTRATION_DONE
};

static const struct swd_driver cmsis_dap_swd_driver = {
	.init = cmsis_dap_swd_init,
	.switch_seq = cmsis_dap_swd_switch_seq,
	.read_reg = cmsis_dap_swd_read_reg,
	.write_reg = cmsis_dap_swd_write_reg,
	.run = cmsis_dap_swd_run_queue,
};

static struct jtag_interface cmsis_dap_interface = {
	.supported = DEBUG_CAP_TMS_SEQ,
	.execute_queue = cmsis_dap_execute_queue,
	.nds32_read_memory = cmsis_dap_asdp_read_memory,
	.nds32_write_memory = cmsis_dap_asdp_write_memory,
	.nds32_edm_execute = cmsis_dap_asdp_edm_execute,
	.nds32_edm_execute_batch = cmsis_dap_asdp_edm_execute_batch,
};

struct adapter_driver cmsis_dap_adapter_driver = {
	.name = "cmsis-dap",
	.transport_ids = TRANSPORT_SWD | TRANSPORT_JTAG,
	.transport_preferred_id = TRANSPORT_SWD,
	.commands = cmsis_dap_command_handlers,

	.init = cmsis_dap_init,
	.quit = cmsis_dap_quit,
	.reset = cmsis_dap_reset,
	.speed = cmsis_dap_speed,
	.khz = cmsis_dap_khz,
	.speed_div = cmsis_dap_speed_div,
	.config_trace = cmsis_dap_config_trace,
	.poll_trace = cmsis_dap_poll_trace,

	.jtag_ops = &cmsis_dap_interface,
	.swd_ops = &cmsis_dap_swd_driver,
};
