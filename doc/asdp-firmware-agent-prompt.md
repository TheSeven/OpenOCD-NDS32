# Firmware agent prompt: migrate ASDP discovery and add pipelined block reads

The read milestone below is complete. For the next milestone, use the
[pipelined-write handoff](asdp-firmware-write-agent-prompt.md); its write
scope supersedes the original read-only scope below.

The host pipelines all bulk bus reads, without ROM/SRAM address allowlists.
The caller accepts block-read semantics even for read-sensitive addresses.
On a later-word failure, preserve the valid prefix and cancel queued later
blocks without target access; do not retry earlier words.

## Integration feedback after USB hub replacement, 2026-11-26

The user replaced the USB hub and confirmed the probe firmware is
unchanged. After returning the probe from DFU to normal CMSIS-DAP mode,
none of the previously reported corruption, USB transport errors or
timeout-window OUT stalls reproduced. Those reports and speculative
firmware-fix directions have been removed from the active handoff.
The finite passing tests do not establish the old faults' root cause.

Validation with the replacement hub:

- Direct PyUSB: 100 consecutive 16-command windows, each command reading
  14 words at 6 MHz. All 22,400 words match the preserved ROM, with
  distinct tags and all OUTs submitted before fetching IN responses.
- Full integration script: one-word/full/partial/multiple windows,
  wrapping tags, raw EDM comparison, malformed requests and unsupported
  writes pass.
- Timeout window: all 16 OUTs are accepted at 100 kHz with a 25 ms
  command budget. The first response reports two correct completed
  words and phase-2 timeout; later commands return canceled. Explicit
  Clock(0)/Clock(6000000), startup and subsequent block read pass.
- OpenOCD's asynchronous libusb path: five consecutive 64 KiB ROM
  dumps at 6 MHz with 16-command windows complete and match the original
  byte-for-byte. Each session shuts down cleanly with Clock(0).

The earlier full CPU/debug regression also passed. No firmware changes,
whole-block retries, host workarounds or reduced queue depth were needed
for these retests. The native probe remains connected, AICE signal leads
disconnected, target halted and probe outputs released. No flash or
protection writes were made.

Current host evidence is in `build/debug/asdp-new-hub-pyusb-stress.log`,
`asdp-new-hub-integration.log`, and `asdp-new-hub-rom-64k-1.log` through
`asdp-new-hub-rom-64k-5.log`, with the matching binary dumps. Historical
pre-replacement evidence remains in the host chronology, not as an active
firmware defect list.

You have a working implementation of the earlier ASDP draft in this
probe firmware workspace. Adapt it to the latest draft and implement the
first memory-read acceleration milestone. Implement, build and test the
firmware, not just a plan. Do not modify the host OpenOCD implementation
as part of this task.

Read the supplied normative specifications:

- [Base protocol](todo/asdp-base-protocol.md)
- [EDM block-transfer extension](todo/asdp-edm-block-read.md)

This prompt describes the delta and first implementation scope. The
specifications define field layouts, errors and state semantics. If
they conflict with existing firmware assumptions, fix those assumptions
rather than retaining an undocumented old layout.

## Scope and invariants

Keep draft base/extension versions at **1.0**. There is no compatibility
requirement with earlier private code revisions. Remove the obsolete
ASDP discovery/Connect/Disconnect handlers; do not leave old aliases
that collide with the new allocations. Preserve unrelated vendor
commands, standard CMSIS-DAP SWD/JTAG and USB transports.

Reuse the proven wire engine, TAP tracking, packet buffers and FIFO
request/response queues. Do not redesign signaling or add speculative
turnaround fixes. Do not globally mask USB interrupts during scans.
Preserve existing clock capability, low-speed USB operation and
disconnect/reset pin release.

No target profiles, IDCODE hard-coding, voltage checks, flash algorithms,
security/protection writes, CPU resume/halt, DIM execution, SBAR fast-memory
or byte/halfword transfers. Only aligned NDS32 EDM bus-word reads are
accelerated in this milestone. Block writes are defined by the ABI but
must be advertised as unsupported for now.

## 1. Replace discovery

Move discovery to fixed opcode **0x9f**. Its request is seven meaningful
bytes:

```text
9f 41 53 44 50 extension_index_u8 page_u8
   A  S  D  P
```

Only exact `ASDP` magic selects this protocol. Preserve/cooperate with
other magic-routed 0x9f handlers; mismatched magic is not ASDP enumeration
termination and must not change ASDP state.

Every successful response starts
`[9f,00,extension_index,page]`. Page 0 then has the common descriptor:

```text
type_id_u32 major_u8 minor_u8 highest_page_u8 reserved_zero_u8
```

Indexes are contiguous; index 0 is the base. Absent indexes return
`[9f,06]`, and no higher index can succeed. A missing page of an existing
extension returns `[9f,07]`, not end-of-list. Reject malformed ASDP
requests with `[9f,01]`. Descriptors and allocations remain stable
within a USB configuration epoch.

For this implementation expose base at index 0 and EDMM at index 1,
each with highest page=0. These are enumeration positions, not operation
IDs. Build the code so handlers use their allocated IDs consistently,
and tests can exercise an alternate allocation.

### Base page 0

Type ID `0x50445341` (`ASDP`), version 1.0. After the common descriptor:

```text
max_physical_hz_u32 clock_id_u8 jtag_id_u8 tms_id_u8 reserved_zero_u8
```

The whole response is 20 meaningful bytes. Example allocation:
clock=0x90, JTAG=0x91, TMS=0x92. Prefer this contiguous allocation if
free, otherwise allocate other free IDs and report the actual mapping.
All operation IDs must be distinct, in 0x80--0x9e, and must not collide
with another handler. Only discovery is fixed at 0x9f.

### EDMM page 0

Type ID `0x4d4d4445` (`EDMM`), version 1.0. After the common descriptor:

```text
transfer_id_u8 descriptor_flags_u8
max_read_words_u16 max_write_words_u16 max_timeout_ms_u16
```

All descriptor flag bits are reserved: **return zero**. There are no
read/write support bits. A maximum of zero means that operation is
unsupported.

For this read-only implementation:

- Choose a free transfer ID, preferably 0x93 with the example base IDs.
- Advertise the implemented read limit, up to
  `floor((DAP_PACKET_SIZE - 8) / 4)` words: 14 with 64-byte packets.
- Advertise maximum write words=0.
- Advertise a supported positive timeout limit no greater than 5000 ms.

With 14 words, 5000 ms and the example allocation:

```text
9f 00 01 00 45 44 4d 4d 01 00 00 00 93 00 0e 00 00 00 88 13
```

Do not hard-code packet size/count into the implementation. Validate
all descriptors against the configured buffers.

## 2. Merge Connect/Disconnect/Clock into the clock operation

The advertised clock handler accepts five bytes:
`[clock_id,requested_hz_u32]`.
Success always returns six:
`[clock_id,00,actual_hz_u32]`.
There is no request version field.

- Zero: release outputs, invalidate TAP and relinquish ASDP ownership;
  return actual_hz=0. Idempotent when already disconnected.
- Nonzero while disconnected: validate/select the rate first, run the
  existing released-line recovery at its slower recovery clock, finish
  in RESET, then use and report the selected normal clock.
- Nonzero while ASDP owns a synchronized session: change only the rate,
  without edges or TAP transitions. Repeating the same rate is not reset.
- Nonzero after an ASDP execution fault: explicitly run recovery.
- If standard SWD/JTAG owns the pins: status 02, no changes, even for zero.
- Invalid/unachievable nonzero rate: status 03 before any state change.
- Recovery failure: status 04, release outputs, leave TAP unknown.

Retain rounding down to the highest supported rate at or below the
request/probe maximum. Do not lower the advertised 6 MHz capability
merely because some engine phases are longer.

Forced recovery of an otherwise synchronized session is now
Clock(0), then Clock(nonzero), with pending commands drained first.
Update internal callers and smoke tests that previously used Connect
or Disconnect. Standard DAP_Disconnect retains its existing global
safe pin-release behavior.

Move the existing JTAG/TMS sequence handlers to their advertised IDs.
Their payloads, capture padding and TAP semantics are unchanged.

## 3. Implement the single EDMM transfer command, reads only

Use its advertised ID, not a discovery index. The 14-byte request header:

| Offset | Field |
| --- | --- |
| 0 | Transfer ID |
| 1 | Request flags: bit 0 WRITE; other bits zero |
| 2 | Tag, u16 |
| 4 | Single TAP IR length, u8, 4--32 |
| 5 | Reserved zero |
| 6 | Starting bus address, u32 |
| 10 | Word count, u16 |
| 12 | Timeout ms, u16 |

Read flags=0; write flags=1. This request flag still exists; it is
independent of the reserved descriptor flag byte. Well-formed WRITE
requests return status 03 with no wire operations because max_write=0.
Prevalidate input bounds, reserved bits, alignment, count/timeout limits
and 32-bit address-range overflow. Never let transport padding become
extra words. Apply the normative malformed-request rules.

Require ASDP ownership, known TAP_IDLE and a completed logical boundary.
The host does connection, qualified startup IR/IDCODE and memory-mode
setup before issuing this command. Do not perform hidden target setup.

Select IR4 once with the supplied IR length, upper bits zero. For each
address A, execute the existing ordinary EDM word-read handshake locally:

1. DR64 TDI low word=0, high word=`(A >> 2) | 0x80000000`.
2. End IDLE, emit 20 logical idle clocks, test TDO bit 63 (ACK).
3. Repeat that phase while ACK=0, bounded by the command deadline.
4. DR64 TDI low word=0, high word=`A >> 2`; same idle clocks and ACK loop.
5. Only after completion ACK, append low captured word and advance A by 4.

Use existing LSB-first serialization, and return numeric words little
endian. Reuse engine setup and batching where practical, but do not
assume SBAR auto-increment or change the wire transaction semantics.
Do not change CPU registers or ACC_CTL. Successful completion leaves
TAP_IDLE, IR4 selected, clock low at a complete boundary.

Deadline starts on execution, not enqueue, and covers the entire block.
Check it even on successful ACK paths and at very low requested clocks.
Keep USB service and epoch/reset aborts responsive.

### Replies and failures

Return the eight-byte header:

```text
transfer_id status tag_u16 completed_words_u16 failed_phase flags_echo
```

For reads, append exactly `4 * completed_words` valid bytes. No filler
for unread words. Success has requested count and phase=0.
Status 01/02/03 has count=0 and phase=0. Status 04 reports an engine
fault; status 05 an ACK timeout. Return only the fully completed prefix,
with phase 1=issue or 2=completion as specified in the ABI.

On execution fault/timeout release outputs, invalidate TAP and latch the
session unusable. Already queued transfers return status 02 without
wire execution. Explicit base Clock(nonzero) recovers; Clock(0) and
discovery remain available. Validation failures preserve a usable
session. Never transparently retry a failed whole block.
