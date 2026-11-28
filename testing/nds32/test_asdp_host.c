/* SPDX-License-Identifier: GPL-2.0-or-later */
#include <assert.h>
#include "jtag/drivers/cmsis_dap.c"
#include "target/nds32_jtag.c"

int debug_level = LOG_LVL_SILENT;
struct adapter_driver *adapter_driver;
static enum tap_state state = TAP_IDLE;
static uint8_t requests[16][64];
static unsigned int submitted, consumed, blocks, largest_window, cancellations;
static bool timeout_block, cleanup_fault, corrupt_tag, transport_fail, no_memory, bad_descriptor;
static unsigned int descriptor_fault;
static unsigned int response_fault;
static unsigned int enabled_taps = 1;
static unsigned int speed_khz = 6000;
static bool writes_supported, unsupported_status;
static uint32_t written_words[256];

void log_printf_lf(enum log_levels level, const char *file, unsigned int line,
		const char *function, const char *format, ...)
{
}

void keep_alive(void)
{
}

unsigned int adapter_get_speed_khz(void)
{
	return speed_khz;
}

int jtag_execute_queue(void)
{
	return ERROR_OK;
}

unsigned int jtag_tap_count_enabled(void)
{
	return enabled_taps;
}

enum tap_state tap_get_state(void)
{
	return state;
}

void tap_set_state_impl(enum tap_state value)
{
	state = value;
}

void tap_set_end_state(enum tap_state value)
{
}

const char *tap_state_name(enum tap_state value)
{
	return "mock";
}

static int write_request(struct cmsis_dap *dap, int size, int timeout)
{
	assert(size <= 64 && submitted - consumed < 16 && timeout >= TIMEOUT_MS);
	if (submitted == consumed)
		submitted = consumed = 0;
	assert(dap->pending_fifo_put_idx == submitted);
	memcpy(requests[submitted++], dap->command, size);
	if (dap->command[0] == 0x86) {
		bool write = dap->command[1] == 1;
		uint16_t count = le_to_h_u16(dap->command + 10);
		assert(dap->command[1] <= 1 && size == 14 + (write ? 4 * count : 0) &&
			count && count <= (write ? 12 : 14) && dap->command[4] == 4 &&
			!dap->command[5] && le_to_h_u16(dap->command + 12) == 5000);
		if (write) {
			uint32_t address = le_to_h_u32(dap->command + 6);
			for (uint16_t i = 0; i < count; i++)
				assert(le_to_h_u32(dap->command + 14 + 4 * i) ==
					((address + 4 * i) ^ 0xa53c96e1));
		}
		blocks++;
		largest_window = MAX(largest_window, submitted);
	}
	return size;
}

static int read_response(struct cmsis_dap *dap, int timeout,
		enum cmsis_dap_blocking blocking)
{
	assert(consumed < submitted && blocking == CMSIS_DAP_BLOCKING);
	assert(dap->pending_fifo_get_idx == consumed);
	uint8_t *request = requests[consumed++];
	uint8_t *response = dap->response;
	memset(response, 0, 64);
	response[0] = request[0];
	if (request[0] == 0x9f) {
		assert(!memcmp(request + 1, "ASDP", 4) && !request[6]);
		response[2] = request[5];
		if (!request[5]) {
			memcpy(response + 4, "ASDP\x01\x00\x00\x00\x80\x8d\x5b\x00\x83\x84\x85\x00", 16);
			if (bad_descriptor)
				response[17] = response[16];
		} else if (request[5] == 1 && !no_memory) {
			memcpy(response + 4, "EDMM\x01\x00\x00\x00\x86\x00\x0e\x00\x00\x00\x88\x13", 16);
			if (writes_supported)
				response[16] = 12;
			switch (descriptor_fault) {
			case 1:
				response[12] = 0x83;
				break;
			case 2:
				response[13] = 1;
				break;
			case 3:
				response[14] = 15;
				break;
			case 4:
				response[18] = response[19] = 0;
				break;
			case 5:
				response[14] = 0;
				response[16] = 12;
				break;
			case 6:
				response[1] = 7;
				return 2;
			case 7:
				response[16] = 13;
				break;
			}
		} else {
			response[1] = 6;
			return 2;
		}
		return 20;
	}
	if (request[0] == 0x83) {
		memcpy(response + 2, request + 1, 4);
		return 6;
	}
	assert(request[0] == 0x86);
	if (transport_fail)
		return ERROR_FAIL;
	uint16_t tag = le_to_h_u16(request + 2);
	h_u16_to_le(response + 2, tag + (corrupt_tag ? 1 : 0));
	uint32_t address = le_to_h_u32(request + 6);
	uint16_t count = le_to_h_u16(request + 10);
	bool write = request[1] == 1;
	response[7] = request[1];
	uint32_t failing_address = 0x1000 + (write ? 12 : 14) * 4;
	if (timeout_block && address >= failing_address) {
		if (address == failing_address) {
			count = 3;
			response[1] = 5;
			response[6] = 2;
		} else {
			count = 0;
			response[1] = 2;
		}
	}
	if (cleanup_fault && address >= failing_address) {
		response[1] = address == failing_address ? 4 : 2;
		if (address != failing_address)
			count = 0;
	}
	if (unsupported_status) {
		response[1] = 3;
		count = 0;
	}
	h_u16_to_le(response + 4, count);
	if (write) {
		assert(writes_supported);
		for (unsigned int i = 0; i < count; i++) {
			assert((address - 0x1000) / 4 + i < ARRAY_SIZE(written_words));
			written_words[(address - 0x1000) / 4 + i] = le_to_h_u32(request + 14 + 4 * i);
		}
		if (response[1] == 5)
			written_words[(address - 0x1000) / 4 + count] = 0xdeadbeef;
	} else {
		for (unsigned int i = 0; i < count; i++)
			h_u32_to_le(response + 8 + i * 4, (address + i * 4) ^ 0xa53c96e1);
	}
	if (address == failing_address) {
		switch (response_fault) {
		case 1:
			h_u16_to_le(response + 4, count + 1);
			break;
		case 2:
			response[7] ^= 1;
			break;
		case 3:
			h_u16_to_le(response + 4, count - 1);
			break;
		case 4:
			response[6] = 1;
			break;
		case 5:
			response[1] = 5;
			response[6] = 1;
			break;
		case 6:
			return 7;
		case 7:
			return write ? 7 : 8 + 4 * count - 1;
		case 8:
			response[1] = 6;
			break;
		case 9:
			response[1] = 2;
			response[6] = 2;
			h_u16_to_le(response + 4, 0);
			break;
		case 10:
			response[1] = 4;
			response[6] = 1;
			break;
		}
	}
	return write ? 8 : 8 + 4 * count;
}

static void cancel_requests(struct cmsis_dap *dap)
{
	cancellations++;
	consumed = submitted;
}

static int unsupported_after_write(struct jtag_tap *tap, uint32_t address,
		uint32_t count, const uint32_t *words, uint32_t *completed)
{
	*completed = 1;
	return ERROR_NOT_IMPLEMENTED;
}

int main(int argc, char **argv)
{
	assert(argc == 2);
	uint8_t command[64], response[64], instruction = 0;
	const struct cmsis_dap_backend backend = {
		.write = write_request, .read = read_response, .cancel_all = cancel_requests,
	};
	struct cmsis_dap dap = {
		.backend = &backend, .command = command, .response = response,
		.packet_size = 64, .packet_usable_size = 64, .packet_count = 16,
	};
	struct jtag_tap tap = {.enabled = true, .ir_length = 4, .cur_instr = &instruction};
	cmsis_dap_handle = &dap;
	andes_sdp = true;
	writes_supported = !strncmp(argv[1], "write-", 6);
	if (!strcmp(argv[1], "zero")) {
		speed_khz = 0;
		assert(cmsis_dap_asdp_connect() == ERROR_JTAG_DEVICE_ERROR && !asdp_connected);
		return 0;
	}
	if (!strcmp(argv[1], "descriptors")) {
		bad_descriptor = true;
		assert(cmsis_dap_asdp_discover() != ERROR_OK);
		bad_descriptor = false;
		for (descriptor_fault = 1; descriptor_fault <= 4; descriptor_fault++)
			assert(cmsis_dap_asdp_discover() != ERROR_OK);
		descriptor_fault = 6;
		assert(cmsis_dap_asdp_discover() != ERROR_OK);
		descriptor_fault = 7;
		assert(cmsis_dap_asdp_discover() != ERROR_OK);
		descriptor_fault = 5;
		assert(cmsis_dap_asdp_discover() == ERROR_OK &&
			!asdp_max_read_words && asdp_max_write_words == 12);
		descriptor_fault = 0;
		assert(cmsis_dap_asdp_discover() == ERROR_OK && !asdp_max_write_words);
		uint32_t word = 0, completed;
		assert(cmsis_dap_asdp_write_memory(&tap, 0x1000, 1, &word, &completed)
			== ERROR_NOT_IMPLEMENTED && !completed && !blocks);
		no_memory = true;
		assert(cmsis_dap_asdp_discover() == ERROR_OK);
		assert(!asdp_max_read_words);
		assert(cmsis_dap_asdp_read_memory(&tap, 0x1000, 1, &word, &completed)
			== ERROR_NOT_IMPLEMENTED && !completed);
		return 0;
	}
	assert(cmsis_dap_asdp_connect() == ERROR_OK);
	assert(asdp_clock_id == 0x83 && asdp_jtag_id == 0x84 && asdp_tms_id == 0x85);
	assert(asdp_actual_hz == 6000000 && state == TAP_RESET);
	state = TAP_DRPAUSE;
	assert(cmsis_dap_asdp_rate(3000) == ERROR_OK && state == TAP_DRPAUSE);
	assert(cmsis_dap_asdp_rate(0) == ERROR_OK && !asdp_connected);
	assert(cmsis_dap_asdp_rate(6000) == ERROR_OK && state == TAP_RESET);
	state = TAP_IDLE;
	if (!strcmp(argv[1], "endian") || !strcmp(argv[1], "write-endian")) {
		struct jtag_interface jtag = {
			.nds32_read_memory = cmsis_dap_asdp_read_memory,
			.nds32_write_memory = cmsis_dap_asdp_write_memory,
		};
		struct adapter_driver adapter = {.jtag_ops = &jtag};
		adapter_driver = &adapter;
		struct target target = {.tap = &tap};
		cores[0] = &target;
		core_count = 1;
		uint8_t buffer[120] = {0};
		if (writes_supported) {
			memcpy(buffer, "\xe1\x86\x3c\xa5\xe5\x86\x3c\xa5\xe9\x86\x3c\xa5", 12);
			assert(nds32_jtag_write_memory(0, 0x1000, 3, buffer, AICE_LITTLE_ENDIAN) == ERROR_OK);
			assert(!memcmp(buffer, "\xe1\x86\x3c\xa5\xe5\x86\x3c\xa5\xe9\x86\x3c\xa5", 12));
			memcpy(buffer, "\xa5\x3c\x86\xe1\xa5\x3c\x86\xe5\xa5\x3c\x86\xe9", 12);
			assert(nds32_jtag_write_memory(0, 0x1000, 3, buffer, AICE_BIG_ENDIAN) == ERROR_OK);
			assert(!memcmp(buffer, "\xa5\x3c\x86\xe1\xa5\x3c\x86\xe5\xa5\x3c\x86\xe9", 12));
			for (unsigned int i = 0; i < 3; i++)
				assert(written_words[i] == ((0x1000 + 4 * i) ^ 0xa53c96e1));
			enabled_taps = 2;
			unsigned int previous_blocks = blocks;
			assert(nds32_jtag_write_memory(0, 0x1000, 3, buffer, AICE_BIG_ENDIAN)
				== ERROR_NOT_IMPLEMENTED && blocks == previous_blocks);
			enabled_taps = 1;
			jtag.nds32_write_memory = unsupported_after_write;
			assert(nds32_jtag_write_memory(0, 0x1000, 3, buffer, AICE_BIG_ENDIAN) == ERROR_FAIL);
			assert(blocks == previous_blocks);
			return 0;
		}
		assert(nds32_jtag_read_memory(0, 0x1000, 3, buffer, AICE_LITTLE_ENDIAN) == ERROR_OK);
		assert(!memcmp(buffer, "\xe1\x86\x3c\xa5\xe5\x86\x3c\xa5\xe9\x86\x3c\xa5", 12));
		assert(nds32_jtag_read_memory(0, 0x1000, 3, buffer, AICE_BIG_ENDIAN) == ERROR_OK);
		assert(!memcmp(buffer, "\xa5\x3c\x86\xe1\xa5\x3c\x86\xe5\xa5\x3c\x86\xe9", 12));
		enabled_taps = 2;
		unsigned int previous_blocks = blocks;
		assert(nds32_jtag_read_memory(0, 0x1000, 3, buffer, AICE_BIG_ENDIAN)
			== ERROR_NOT_IMPLEMENTED && blocks == previous_blocks);
		enabled_taps = 1;
		memset(buffer, 0, sizeof(buffer));
		timeout_block = true;
		assert(nds32_jtag_read_memory(0, 0x1000, 30, buffer, AICE_BIG_ENDIAN) == ERROR_TARGET_TIMEOUT);
		for (unsigned int i = 0; i < 17; i++)
			assert(be_to_h_u32(buffer + 4 * i) == ((0x1000 + 4 * i) ^ 0xa53c96e1));
		for (unsigned int i = 17 * 4; i < sizeof(buffer); i++)
			assert(!buffer[i]);
		return 0;
	}
	if (!strcmp(argv[1], "malformed") || !strcmp(argv[1], "write-malformed")) {
		for (response_fault = 1; response_fault <= 10; response_fault++) {
			uint32_t words[30] = {0}, completed;
			uint32_t prefix = writes_supported ? 12 : 14;
			if (writes_supported) {
				for (unsigned int i = 0; i < 30; i++)
					words[i] = (0x1000 + 4 * i) ^ 0xa53c96e1;
				assert(cmsis_dap_asdp_write_memory(&tap, 0x1000, 30, words, &completed) != ERROR_OK);
			} else {
				assert(cmsis_dap_asdp_read_memory(&tap, 0x1000, 30, words, &completed) != ERROR_OK);
				for (unsigned int i = 0; i < prefix; i++)
					assert(words[i] == ((0x1000 + 4 * i) ^ 0xa53c96e1));
				for (unsigned int i = prefix; i < 30; i++)
					assert(!words[i]);
			}
			assert(completed == prefix && !asdp_connected && consumed == submitted);
			assert(cmsis_dap_asdp_rate(0) == ERROR_OK);
			assert(cmsis_dap_asdp_rate(6000) == ERROR_OK);
			state = TAP_IDLE;
		}
		return 0;
	}
	if (!strcmp(argv[1], "cleanup-endian") || !strcmp(argv[1], "write-cleanup-endian")) {
		struct jtag_interface jtag = {
			.nds32_read_memory = cmsis_dap_asdp_read_memory,
			.nds32_write_memory = cmsis_dap_asdp_write_memory,
		};
		struct adapter_driver adapter = {.jtag_ops = &jtag};
		adapter_driver = &adapter;
		struct target target = {.tap = &tap};
		cores[0] = &target;
		core_count = 1;
		uint8_t buffer[112] = {0};
		uint32_t count = writes_supported ? 24 : 28;
		for (unsigned int i = 0; writes_supported && i < count; i++)
			h_u32_to_be(buffer + 4 * i, (0x1000 + 4 * i) ^ 0xa53c96e1);
		cleanup_fault = true;
		int result = writes_supported ?
			nds32_jtag_write_memory(0, 0x1000, count, buffer, AICE_BIG_ENDIAN) :
			nds32_jtag_read_memory(0, 0x1000, count, buffer, AICE_BIG_ENDIAN);
		assert(result == ERROR_JTAG_DEVICE_ERROR && !asdp_connected && consumed == submitted);
		for (unsigned int i = 0; i < count; i++) {
			uint32_t value = (0x1000 + 4 * i) ^ 0xa53c96e1;
			assert(be_to_h_u32(buffer + 4 * i) == value);
			if (writes_supported)
				assert(written_words[i] == value);
		}
		return 0;
	}
	if (!strcmp(argv[1], "cleanup") || !strcmp(argv[1], "write-cleanup")) {
		uint32_t limit = writes_supported ? 12 : 14;
		for (unsigned int extra = 0; extra <= 2; extra += 2) {
			uint32_t words[30] = {0}, completed;
			uint32_t count = 2 * limit + extra;
			memset(written_words, 0, sizeof(written_words));
			if (writes_supported)
				for (unsigned int i = 0; i < count; i++)
					words[i] = (0x1000 + 4 * i) ^ 0xa53c96e1;
			cleanup_fault = true;
			int result = writes_supported ?
				cmsis_dap_asdp_write_memory(&tap, 0x1000, count, words, &completed) :
				cmsis_dap_asdp_read_memory(&tap, 0x1000, count, words, &completed);
			assert(result == ERROR_JTAG_DEVICE_ERROR && completed == 2 * limit &&
				!asdp_connected && consumed == submitted);
			for (unsigned int i = 0; i < completed; i++) {
				uint32_t value = (0x1000 + 4 * i) ^ 0xa53c96e1;
				assert(words[i] == value);
				if (writes_supported)
					assert(written_words[i] == value);
			}
			for (unsigned int i = completed; i < count; i++)
				assert(writes_supported ? !written_words[i] : !words[i]);
			cleanup_fault = false;
			assert(cmsis_dap_asdp_rate(0) == ERROR_OK);
			assert(cmsis_dap_asdp_rate(6000) == ERROR_OK);
			state = TAP_IDLE;
		}
		return 0;
	}
	if (writes_supported) {
		uint32_t words[201], completed;
		for (unsigned int i = 0; i < ARRAY_SIZE(words); i++)
			words[i] = (0x1000 + 4 * i) ^ 0xa53c96e1;
		asdp_next_tag = 65530;
		if (!strcmp(argv[1], "write-timeout"))
			timeout_block = true;
		else if (!strcmp(argv[1], "write-tag"))
			corrupt_tag = true;
		else if (!strcmp(argv[1], "write-transport"))
			transport_fail = true;
		else if (!strcmp(argv[1], "write-unsupported"))
			unsupported_status = true;
		else
			assert(!strcmp(argv[1], "write-pipeline"));
		int result = cmsis_dap_asdp_write_memory(&tap, 0x1000, ARRAY_SIZE(words), words, &completed);
		assert(largest_window == 16);
		if (timeout_block) {
			assert(result == ERROR_TARGET_TIMEOUT && completed == 15 && blocks == 16);
			assert(written_words[15] == 0xdeadbeef && !asdp_connected);
			for (unsigned int i = 0; i < 15; i++)
				assert(written_words[i] == words[i]);
			for (unsigned int i = 16; i < ARRAY_SIZE(words); i++)
				assert(!written_words[i]);
		} else if (corrupt_tag || unsupported_status || transport_fail) {
			assert(result != ERROR_OK && !completed && blocks == 16 && !asdp_connected);
			if (transport_fail)
				assert(asdp_transport_error && cancellations == 1);
		} else {
			assert(result == ERROR_OK && completed == ARRAY_SIZE(words) && blocks == 17 &&
				state == TAP_IDLE && instruction == 4 && !tap.bypass);
			assert(!memcmp(written_words, words, sizeof(words)));
		}
		assert(consumed == submitted);
		assert(!dap.pending_fifo_get_idx && !dap.pending_fifo_put_idx);
		for (unsigned int i = 0; i < ARRAY_SIZE(words); i++)
			assert(words[i] == ((0x1000 + 4 * i) ^ 0xa53c96e1));
		return 0;
	}
	uint32_t words[231], completed;
	memset(words, 0, sizeof(words));
	asdp_next_tag = 65530;
	if (!strcmp(argv[1], "timeout"))
		timeout_block = true;
	else if (!strcmp(argv[1], "tag"))
		corrupt_tag = true;
	else if (!strcmp(argv[1], "transport"))
		transport_fail = true;
	else
		assert(!strcmp(argv[1], "pipeline"));
	int result = cmsis_dap_asdp_read_memory(&tap, 0x1000, 231, words, &completed);
	assert(largest_window == 16);
	if (timeout_block) {
		assert(result == ERROR_TARGET_TIMEOUT && completed == 17 && !asdp_connected);
		assert(consumed == submitted && blocks == 16);
	} else if (corrupt_tag) {
		assert(result != ERROR_OK && !completed && !asdp_connected);
		assert(consumed == submitted && blocks == 16);
	} else if (transport_fail) {
		assert(result != ERROR_OK && !completed && !asdp_connected &&
			asdp_transport_error && cancellations == 1);
		assert(cmsis_dap_asdp_rate(6000) == ERROR_JTAG_DEVICE_ERROR);
	} else {
		assert(result == ERROR_OK && completed == 231 && blocks == 17 &&
			state == TAP_IDLE && instruction == 4 && !tap.bypass);
	}
	for (uint32_t i = 0; i < completed; i++)
		assert(words[i] == ((0x1000 + 4 * i) ^ 0xa53c96e1));
	for (uint32_t i = completed; i < 231; i++)
		assert(words[i] == 0);
	assert(!dap.pending_fifo_get_idx && !dap.pending_fifo_put_idx);
	return 0;
}
