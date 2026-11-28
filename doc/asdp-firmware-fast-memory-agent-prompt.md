# Firmware agent prompt: SBAR fast-memory transfers

The existing ASDP/EDMM 1.0 read/write implementation and USB timing fixes
pass host and hardware integration. Add an ACK-gated SBAR/FAST path
for the existing EDMM block command, preserving the external ABI and its
memory semantics. The previously specified cleanup-error response remains
valid; the host has been updated for it. No new opcode, discovery flag,
extension, version bump, flash algorithm or target address profile.

Read [the EDMM specification](asdp-edm-block-read.md), especially its
response, deadline and SBAR clobber rules, and the
[measured fast-memory wire behavior](../../docs/wire-protocol.md#sbar-and-fast-word-memory).
Continue using the existing JTAG/SDP serializer, TAP tracking, 16-credit
FIFO, bounded abort, USB interrupt service and ownership machinery.
Do not globally mask USB interrupts or change ordinary SWD/JTAG.

## What was observed

On BP1048B2, native PY32 raw JTAG commands at requested 6 MHz:

- Miscellaneous register 1 is SBAR; IR=5 accesses it using DR38 and the
  existing two-phase misc handshake. An aligned read address selects
  auto-incrementing reads; `address | 1` selects writes.
- IR=6 uses DR33: low 32 bits are data and bit 32 is issue/ACK. Captured
  data/ACK belong to the previous request. With 20 logical IDLE clocks
  after each scan, packed sequential scans read 14 ROM words and wrote
  12 patterned SRAM words correctly. The host also verified a 14-word
  read and 12-word write using packed pipelined scans.
- Five issue=1 scans with zero explicit idle clocks advanced SBAR only
  three words and produced ACKs `0,0,1,0,1` followed by a final ACK=0.
  A subsequent scan is not automatically accepted simply because it
  was sent. Do not assume a continuously issued pipeline is safe when
  prior ACKs are delayed or operations fail.
- Extra issue=0 scans after acknowledged serial reads produced ACK=0 and
  did not advance SBAR. This is not exhaustive proof of delayed-ACK or
  fault behavior.
- A 34-bit guarded scan can capture the previous data/ACK before
  choosing whether to issue the next word. It passed 14-word ROM reads,
  12-word patterned SRAM writes, forced delayed ACK, and controlled
  stops before and after the next write issue. Clearing a partial shift
  with zero bits also passed at four bit positions. This is not a test
  of actual USB resets, waveform faults or side-effectful peripherals.

## Required first implementation

1. Keep the existing request, limits, flags, tags, endianness and response
   format. Only aligned incrementing word reads/writes are requested.
   The host continues to choose bus access and can request side-effectful
   addresses; do not introduce ROM/SRAM allowlists or prefetch.
2. Set SBAR to `address` for reads or `address | 1` for writes via the
   existing IR5/DR38 misc write handshake, including ACKs and 20 logical
   IDLE clocks, before every block. SBAR is clobbered; do not save or
   restore it. Never change ACC_CTL or CPU registers.
3. Select IR6 once. Issue the first word in an ordinary DR33 scan with
   issue=1, followed by 20 logical IDLE clocks. Ignore its stale capture.
   For each outstanding word, enter SHIFT_DR and shift 33 bits with
   TMS=0: a dummy zero, followed by the **next** numeric data word
   LSB-first (zero for reads or if there is no next word). Capture the
   previous word's 32 data bits and ACK. Do not exit SHIFT_DR yet.
   If ACK=1, store the read data and count that word completed **before**
   choosing whether to issue another. Check the deadline, abort/reset
   and cancellation state. Then shift one final bit with TMS=1: TDI=1
   only if ACK=1, another word remains, and execution may continue;
   otherwise TDI=0. Exit through UPDATE_DR to IDLE and emit 20 logical
   IDLE clocks. The resulting 34-bit scan discards the dummy, placing
   the next word and selected issue bit in the 33-bit DR.
   If ACK=0, issue must be zero; keep the same outstanding word and
   poll using another guarded 34-bit scan. Never advance the input index
   or issue a new memory operation until the previous ACK is recorded.
   The final word's guarded scan always uses issue=0. Enforce the block
   deadline during every stage, including repeated polls.
4. Count a word only after its completion ACK. Do not retry an uncertain
   read or write, including after a timeout, reset or USB failure. A
   timed-out write may already have changed the interrupted word.
5. On success reselect IR4 and end at TAP_IDLE so the current OpenOCD
   cached TAP/IR state remains accurate. The resulting SBAR value is
   unspecified; a raw FAST caller must explicitly set it before use.

This is not the unsafe unconditional one-scan-per-word pipeline: the
next issue bit is chosen only after seeing the prior ACK. Keep the
existing IR4 path until the guarded path passes the tests below. If the
serializer cannot make that decision within SHIFT_DR, use a serialized
issue/completion implementation instead; never replay or fall back
after a target access has started. The vendor implementation's
whole-block retry is **not** acceptable for this ABI.

## Deadlines and failures

The normal command timeout includes SBAR setup, all memory work and final
IR/TAP reconciliation. If the deadline or an execution fault occurs,
perform only safe cleanup while the transport and TAP remain usable, with
**at most 1000 ms** additional bounded cleanup. No target-memory retries
during cleanup and no SBAR restoration. If reset, disconnect or waveform
failure makes the transport/TAP unusable, abort
promptly and report SBAR state as uncertain rather than driving through
an unsafe recovery. A usable TAP alone does not establish that an
unacknowledged bus operation has stopped: do not rewrite SBAR while it
could interfere with an in-flight access. If necessary safe cleanup
cannot be completed within the bound, report cleanup failure. USB must
remain responsive.

If cancellation or a deadline interrupts a guarded scan while the TAP
is known to be in SHIFT_DR and the transport remains usable, do not
blindly exit to UPDATE_DR with a partly shifted request. Shift 33 zero
bits with TMS=0, then a final zero with TMS=1, and exit through UPDATE_DR.
This intentionally issues no new word; keep any already acknowledged
prefix. Use only bounded cleanup time. If the transport or TAP becomes
unknown, this clearing sequence is not safe to assume possible, and a
later TAP reset may itself pass through UPDATE_DR with partial contents.
Investigate and test the actual reset/recovery path before claiming safe
recovery; report the uncertainty if it cannot be controlled.

Report the actual acknowledged prefix. A memory ACK timeout with
successful cleanup is status 05, phase 1 or 2, completed<count. An
SBAR setup or cleanup/reconciliation fault is status 04, phase 0, with
the actual completed prefix. If all words completed but cleanup failed or
missed its deadline, status 04, phase 0, completed=count is explicitly
valid and still means failure. For reads include all completed data. The host has
been updated to accept this case and return an error without losing the
data/count. It will still reject status 04 with completed=count and a
nonzero phase, and status 05 with completed=count.

On any execution failure, cancel later queued requests without executing
them, release outputs, invalidate TAP/IR and require explicit recovery.
Never silently fall back to IR4 after any target access. Validation
failures before execution still leave a usable session.

## Acceptance tests and coordination

- Unit-test SBAR setup without per-block save/restore and exact IR5/DR38,
  initial IR6/DR33 and guarded IR6/DR34 sequences, the dummy-bit
  alignment, continuous SHIFT_DR, data order, conditional issue bit,
  20 logical IDLE clocks, final IR4/IDLE and both target endiannesses at
  the host boundary.
- Simulate delayed ACKs, deadline expiry before/after issuing a word,
  including stops after each logical clock of the guarded scan and
  around UPDATE_DR; execution fault, reset/disconnect, and SBAR
  setup/reconciliation failure. Model read side effects and distinguishable
  write effects, not just returned data.
  Assert no later request or duplicated word, accurate completed prefixes,
  at most the single unacknowledged current word has uncertain effects
  when the TAP remains usable, bounded safe cleanup, correct queued
  cancellation and error response. Exercise clearing partial scans at
  every bit position and distinguish this from unrecoverable transport
  loss, where the effects and reset path may be uncertain.
  Test cleanup failure both before and after the last word, including
  full read data on status 04/completed=count/phase=0.
- Coordinate exclusive access before hardware tests. Compare fast reads
  to the preserved ROM and writes to backed-up SRAM, including 1, 12,
  13, 14 and multi-window lengths, patterned data, and 100 sixteen-credit
  windows. Save and restore SRAM and SBAR in the test harness, verifying
  both; this is not a per-block firmware requirement. Use a halted
  target. Do not access invalid peripherals or alter flash, protection,
  OTP, fuses, watchdog, CPU registers or cache state.
- Capture representative SW_CLK/SW_D to verify scan counts, ACK ordering
  and idle clocks. Compare end-to-end single-block and pipelined
  throughput with the existing IR4 firmware at the same clock, memory
  region and workload. Keep the current IR4 path until the fast path
  satisfies these tests; report results and any failure rather than
  guessing at a speedup.
