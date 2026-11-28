# Firmware agent prompt: add pipelined ASDP EDM block writes

This is the completed IR4 write milestone. For subsequent SBAR/FAST work,
use the [fast-memory handoff](asdp-firmware-fast-memory-agent-prompt.md);
the IR4-specific restrictions below describe this earlier milestone.

## USB timing fixes and write integration retest, 2026-11-28

The subsequent firmware passed the following tests with the native probe
at 6 MHz:

- The read integration suite, including 64-byte responses, multiple
  16-command windows, timeout prefixes, cancellation and recovery.
  Another 100 consecutive read windows matched 89,600 ROM bytes.
- SRAM writes of 1, 12, 13, 192, 201 and 384 words, followed by 100
  16-command write/readback windows. Write timeout prefix and cancellation
  passed. The original 4 KiB SRAM was restored and read back.
- OpenOCD uploaded the actual 1,116-byte flasher helper into SRAM;
  byte-for-byte readback matched and the saved SRAM was restored and
  compared. This did not execute the helper or modify flash.
- The full CPU/debug suite passed, including CPU/bus memory, registers,
  stepping, breakpoints, watchpoint and scratch-state restoration.
  An OpenOCD 64 KiB ROM dump matched the preserved original.
- The 34 focused host regressions passed.

A 24 MHz digital capture, `build/debug/asdp-timingfix-usb.sr`, includes
short and full-length reads and four 16-command windows. The stock
sigrok USB decoder parsed the packets with no invalid packet, PID or CRC
errors. Measured initial SYNC transition intervals were predominantly
16 samples (667 ns) for host tokens, device handshakes and device DATA;
the occasional 15-sample interval is consistent with sample
quantization. All 603 observed IN data attempts were ACKed; no missing
ACK or STALL was decoded. The 1,870 NAKs observed in the capture were
GET_REPORT IN polls; none were observed on OUT packets or SET_REPORT IN
status. This is a finite digital capture, not an analog USB compliance
test or proof that errors cannot recur.

Representative throughput was about 5.6 kB/s for 448-word reads and
5.5 kB/s for 384-word writes, including the test's command/response
overhead. Logs are `build/debug/asdp-timingfix-read-integration.log`,
`asdp-timingfix-read-stress.log`, `asdp-timingfix-write-integration.log`,
`asdp-timingfix-helper-upload.log`, `asdp-timingfix-full-cpu.log` and
`asdp-timingfix-rom-64k.log`. The probe was cleanly disconnected and
the target left halted. Flash and debug security were not modified.

## Earlier USB failure and capture, 2026-11-28

The following describes the earlier firmware revision, before the USB
timing fixes above. Its failure did not reproduce in this retest.

The 64-byte dequeue problem below no longer reproduces immediately: the
1/13/1/14/1-word sequence returned the correct distinct tags, and one
16-command window of 14-word reads passed. However, consecutive windows
still fail reproducibly: direct PyUSB received `LIBUSB_ERROR_PIPE` during
the second window in two fresh-epoch tests. Another test failed in its
first window. SRAM writes have not been attempted.

A 24 MHz logic-analyzer capture of USB D+/D- and debug clock/data shows:

- The failing transfer is a GET_REPORT data stage, not a decoded STALL.
  For tag `0x00db`, the first three GET_REPORTs of the second window
  completed; during the fourth, the host stopped after three consecutive
  unacknowledged transmissions of the same DATA0 packet.
- The packet payload `84 c0 3c 0d fb 9d 50 00` and its wire CRC16
  `c2 5c` are identical across those three attempts; the CRC is correct
  in the digital capture. Earlier packets also required retransmission.
  In this capture, 157 GET_REPORT data packets were ACKed and 45 were not;
  these counts include retries, not unique payloads. Investigate why the
  host/hub does not acknowledge the packets despite their captured CRC.
- Device DATA packets in this capture have initial SYNC transitions about
  14 samples apart at 24 MHz (583 ns), while later payload bits and host
  tokens are approximately 16 samples (667 ns). Some device handshake
  SYNC transitions measure 12 samples (500 ns). These are digital-probe
  measurements, not an analog timing certification; check USB clocking,
  PHY/transmit timing and signal integrity at the receiver. The stock
  sigrok decoder cannot decode these shortened device SYNCs; the repeated
  payload and CRC above were decoded using the measured timing. Do not
  assume the waveform difference proves the root cause.
- 639 decoded NAKs occurred on GET_REPORT IN data polling, all within
  1 ms of debug clock edges on both sides. No NAK was observed in
  SET_REPORT data, SET_REPORT status, or GET_REPORT status in this
  capture. No STALL was decoded. This establishes only the observed
  cases, not that other stages can never NAK.

Non-pipelined latency is mainly USB control-transfer scheduling rather
than lazy polling. In a one-word example the SET_REPORT setup, OUT data,
IN status, GET_REPORT setup, IN data, and OUT status began at roughly
105.132, 106.029, 107.028, 108.019, 109.038 and 110.039 ms in the
capture. The next SET_REPORT began at 111.039 ms. The debug burst ran
from 106.286 to 106.956 ms, followed by the next at 112.291 ms. The
high-speed hub serves this 1.5 Mbit/s device through split transactions;
the observed roughly 1 ms stage spacing explains the approximately 6 ms
request/response time in this setup. During a longer 13-word request,
GET_REPORT IN NAKs were polled approximately every 125 us while debug
work continued, rather than backing off for milliseconds.

Evidence: `build/debug/asdp-fixed-usb-failure.sr`,
`asdp-fixed-usb-failure.log`, `asdp-fixed-usb-failure-transactions.txt`,
`asdp-fixed-usb-capture.sr`, `asdp-fixed-usb-transactions.txt`, and
`asdp-fixed-read-retest.log`. The probe was reset after failure. Debug
security, flash and SRAM writes were not touched. Requalify reliable USB
reads and full FIFO windows before resuming the write acceptance tests.

## Previous full-length response blocker, 2026-11-27

Discovery correctly advertises reads=14, writes=12 and sixteen credits.
However, the new firmware regresses the read/USB response path before
SRAM write testing can start. Direct PyUSB reproduces this after a fresh
probe USB reset, without OpenOCD or cache operations:

| Request tag | Read words | Reply length | Returned tag |
| --- | --- | --- | --- |
| 100 | 1 | 12 | 100 |
| 101 | 13 | 60 | 101 |
| 102 | 1 | 12 | 102 |
| 103 | 14 | 64 | 103 |
| 104 | 1 | 64 | **103 (stale)** |

After a full 64-byte response, subsequent GET_REPORT reads repeatedly
return that same packet instead of consuming the response FIFO.
The following Clock(0) reply is also masked by the stale packet.
OpenOCD correctly rejects mismatched tags; do not weaken host validation,
reduce the advertised read limit or add blind retries to hide this.

Inspect EP0 IN completion/status-stage handling for the case where response
length exactly equals host wLength=64, versus short responses. Ensure
response ownership/credit is released exactly once at actual completion.
This was a reproducible boundary condition at the time, distinct from
the earlier hub-related intermittent failures. The 2026-11-28 retest above
shows that this exact immediate stale-response symptom has been addressed.

Evidence: `build/debug/asdp-write-read-length-isolation.log` and
`asdp-write-fresh-read.log`. Fix/retest this boundary and read regressions
before write/stub tests. No SRAM or flash write requests were submitted;
the probe was reset afterward to release outputs.

You have a working ASDP/EDMM 1.0 implementation with probe-offloaded
block reads. Implement, build and test the next milestone: ordinary EDM
bus-word writes using the existing unified transfer command. Do not
modify OpenOCD as part of this task; the host implementation will proceed
separately against the same ABI.

The primary use case is uploading flasher stubs and staging flash-image
data in target SRAM. This is RAM transfer acceleration, not probe-side
flash programming.

Read the existing normative specifications:

- [Base protocol](../../docs/asdp-base-protocol.md)
- [Unified EDM block transfers](asdp-edm-block-read.md)

The write format and transaction are already specified. Do not invent
another extension, opcode, support flag, discovery page or version bump.
Keep base and EDMM versions at **1.0**.

## Preserve the qualified baseline

After replacement of the USB hub, unchanged firmware passed 100 direct
16-command read windows, five matching 64 KiB OpenOCD ROM dumps, and
timeout/cancellation/recovery tests. The earlier full CPU/debug suite
also passed. Those earlier symptoms did not reproduce in that retest;
the later, separately captured USB failure is described above.

Preserve indexed 0x9f discovery with ASDP magic, dynamic operation IDs,
merged Clock semantics, reads, standard CMSIS-DAP operations, USB
transports, packet-count credits and FIFO ordering. Keep the existing
6 MHz capability. Reuse the established serializer, TAP tracking, ACK
handling and abort/recovery paths. Do not globally mask USB interrupts.

Implement/build/unit-test independently now. Coordinate exclusive probe
and target access with the host agent before hardware tests; do not run
concurrent sessions or overwrite another test's SRAM working area.

## 1. Advertise write support in the existing EDMM descriptor

Leave descriptor flags zero and preserve maximum read words. Set maximum
write words to the implemented positive limit:

```text
max_write_words <= min(65535, floor((DAP_PACKET_SIZE - 14) / 4))
```

For 64-byte packets, advertise **12 words** if the implementation supports
that limit. Do not hard-code it for other packet sizes. Preserve the
existing positive timeout limit, no greater than 5000 ms, and advertised
transfer ID. Allocations/properties remain stable within the USB epoch.

Example page 0 with reads=14, writes=12, timeout=5000 and transfer ID 0x93:

```text
9f 00 01 00 45 44 4d 4d 01 00 00 00 93 00 0e 00 0c 00 88 13
```

There are still no read/write support bits: a zero maximum means
unsupported. Report support only after writes are actually implemented.

## 2. Accept WRITE in the existing transfer command

Use the advertised transfer ID C. The common 14-byte header remains:

```text
C flags_u8 tag_u16 ir_length_u8 reserved_zero_u8
address_u32 word_count_u16 timeout_ms_u16
```

Flags=0 selects reads; flags=1 selects writes. Other flag bits remain
reserved. Write requests contain `word_count` numeric little-endian u32
values immediately after the header. Meaningful request length is
`14 + 4 * word_count`; a 12-word request occupies 62 bytes.

Prevalidate the whole request before selecting IR or generating clocks:
reserved fields, IR length 4--32, aligned address, nonzero count within
the write limit, timeout within the advertised limit, complete payload
and 32-bit address-range overflow using non-wrapping arithmetic.
`address + 4 * count == 2^32` is not itself overflow beyond the range.
Ignore transport padding, never treat it as additional words.
Malformed requests return status 01 without target work and preserve a
usable session. Follow the normative tag/flags echo rules even on errors.

Require ASDP ownership, synchronized TAP_IDLE and a complete logical
boundary, exactly as for reads. No hidden target setup or recovery.
Do not add device/address allowlists; hardware tests use agreed SRAM.

Example: write 0x11223344 and 0xa53c96e1 at 0x20001000, tag 0x1234,
IR length 4, timeout 5000, example transfer ID 0x93:

```text
request:  93 01 34 12 04 00 00 10 00 20 02 00 88 13
          44 33 22 11 e1 96 3c a5
response: 93 00 34 12 02 00 00 01
```

These are protocol numeric words. Write each value unchanged; target
buffer-endianness conversion belongs to the host. Do not special-case
or byte-swap flasher instruction bytes.

## 3. Execute ordinary EDM writes locally

Select IR4 once per block using the supplied IR length, upper bits zero,
then end IDLE. For each address A and numeric data word D:

1. Issue DR64: low 32 TDI bits D; high 32 bits
   `(A >> 2) | 0xc0000000`.
2. End IDLE, emit 20 logical idle clocks, inspect captured bit 63 ACK.
   While ACK=0, repeat only this phase within the block deadline.
3. Completion DR64: low 32 TDI bits D; high 32 bits
   `(A >> 2) | 0x40000000`.
4. Apply the same idle clocks and ACK loop. Only after completion ACK
   count the word completed, then advance A by four.

Success leaves TAP_IDLE and IR4 selected. Reuse the same handshake
machinery as reads; no SBAR, FASTWRITE or implicit auto-increment.
The deadline starts on execution, not enqueue, and covers the whole
block including IR selection, successful scans and idle clocks. Preserve
USB service and bounded epoch/reset/disconnect aborts.

Do not modify CPU registers, ACC_CTL, caches or execution state. Cache
synchronization before running a stub is the host/target layer's job.
Do not initialize flash controllers or perform flash, OTP, protection,
fuse or debug-security operations.

## 4. Return precise results and preserve FIFO semantics

Every write response has exactly eight meaningful bytes and no data:

```text
C status tag_u16 completed_words_u16 failed_phase flags_echo
```

Success: full requested count, phase=0, flags=1. Preserve existing status
01/02/03 validation/unavailable/unsupported semantics and status 04/05
execution-fault/ACK-timeout semantics. Report only the fully acknowledged
prefix; phase 1/2 identifies the interrupted handshake.

The interrupted word may already have changed memory even if not counted.
Acknowledged completion is not independent readback verification. Do not
roll back, read back internally, retry the whole block or claim success
for a partial result. The normal per-phase ACK loop is not a whole-block
retry.

On execution fault/timeout, release outputs and invalidate/latch the
session unusable. Accepted later transfers return status 02 without
target operations until explicit Clock recovery. Validation failures do
not poison the session.

Allow the advertised 16 outstanding commands before response reads.
Keep requests, execution and responses FIFO. Retain request payloads
until execution has consumed them and response storage until USB
completion; do not recycle unread results. Read/write commands share
credits and the fault latch. No implicit flush or reordering on direction
changes; do not require an IN after every write.

## 5. Acceptance tests and handoff

- Test descriptor limits and alternate advertised IDs, exact write request
  and eight-byte response layouts, flags/tag echoes, truncated payloads,
  zero/excess counts, alignment, timeout limits and address overflow.
  Invalid requests must generate no wire traffic.
- With simulated ACKs, verify D/address/flags in both DR phases, the
  20 idle clocks, retries of only the current phase and final IDLE/IR4.
  Inject failure in each phase after a nonempty completed prefix.
  Verify uncertain interrupted-word effects and later-command cancellation.
- On exclusively assigned target SRAM, save the working region and restore
  it afterward. Compare raw EDM and accelerated readback after single-word,
  full 12-word, short final-block and multiple-window writes. Use distinct
  address-dependent patterns, zeros, all ones and high-bit values.
- Submit sixteen write commands before reading responses; verify tags,
  FIFO order and all 192 words by readback. Repeat at least 100 windows
  with changing data/tags, plus mixed full/short requests and tag wrap.
- Exercise ordered write-then-read requests on SRAM through the shared
  FIFO, and cancellation of either direction after an earlier fault.
  Do not manufacture failures with invalid peripheral writes; use
  simulation or controlled deadlines on the agreed SRAM region.
- Re-run read regressions and standard DAP/Clock/recovery tests. Preserve
  responsiveness during low-clock deadlines and USB reset/epoch aborts.
- Report build/test commands, actual descriptor bytes, changed files,
  throughput for one-block versus 16-command windows, and any limitations.
  Measure at the same clock/region; do not infer speedup from queue depth.

The host agent will separately validate actual flasher-stub and staging
uploads, byte-for-byte accelerated readback, target-side cache
synchronization and execution of the uploaded stub. Do not add a flash
algorithm or launch a stub automatically in the probe firmware.
