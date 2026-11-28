# ASDP extension: pipelined NDS32 EDM block transfers

Extension ABI version 1.0 on draft ASDP base protocol 1.0. The host
implements pipelined reads and writes, subject to probe discovery. Probe
implementations may use either the IR4 transaction or the guarded FAST
sequence. This supersedes the earlier two-opcode read-only proposal.

## Purpose

Move NDS32 bus-word transfers and their acknowledgement loops into
the probe. Transfer several consecutive words per command, and permit up
to the standard DAP packet-count limit of commands outstanding.

These are separate optimizations:

1. Block offload removes host round trips between EDM phases and words.
2. USB command pipelining overlaps target execution and transport, and
   can avoid waiting for an unavailable response before submitting more
   work. It does not eliminate USB bytes or control-transfer stages.
3. SBAR/fast-memory can reduce target-side wire work further; see the
   separate [firmware handoff](asdp-firmware-fast-memory-agent-prompt.md).

Without an advertised compatible extension, OpenOCD falls back to IR4
and performs a two-phase DR64 transaction per word. With the extension,
its bulk bus callbacks submit and drain windows of block commands.

## Scope and compatibility

- Use the magic-routed, indexed/paged ASDP_Info (0x9f) discovery specified in
  [the base protocol](../../docs/asdp-base-protocol.md).
  The draft remains version 1.0 despite layout changes; earlier revisions
  need not interoperate before stabilization.
- Allocate just one vendor opcode for this extension and advertise it
  in the descriptor. It is dynamic, not necessarily 0x93.
  Base operation IDs are also advertised; preserve standard DAP commands.
- Only a single enabled NDS32 TAP is supported. The host supplies its IR
  length. Multi-TAP chains use the existing raw-JTAG fallback.
- Transfer aligned 32-bit words through the EDM bus path only. Do not execute
  DIM code, change CPU registers, resume/halt the CPU, initialize memory
  controllers, or change ACC_CTL. A block transfer may clobber SBAR as
  described below.
- No flash algorithms, device IDs, address-range profiles, protection
  changes, voltage checks, or new clock caps.
- The host establishes the target and desired memory mode using existing
  commands. A bus read is not automatically equivalent to a CPU/cache
  read. CPU access and byte/halfword accesses retain the existing path.
- Pipeline all bulk bus reads, without address-range gating. The caller's
  request establishes that block reads are acceptable, including MMIO.
  Preserve the valid prefix if a later word crosses an invalid boundary;
  never retry completed words or fail them because a later word failed.
  "Read" does not mean "side-effect-free" for arbitrary MMIO.

All multibyte fields are little endian. Lengths exclude HID report IDs.
Ignore transport padding, never interpret it as extra commands. Use the
existing packet size/count and command/response queues. Do not hard-code
64-byte packets or a queue depth of 16.

## Extension descriptor through ASDP_Info

Discover by reading page 0 of successive indexes using
`[9f,"ASDP",extension_index,page]`.
No separate discovery opcode or feature bit in the base descriptor.
The base extension is index 0; this extension has no fixed index.
Its type ID is **0x4d4d4445**, little-endian bytes `EDMM`.

Page 0 has twenty meaningful response bytes:

| Offset | Size | Field |
| --- | --- | --- |
| 0 | 1 | ASDP_Info command = 0x9f |
| 1 | 1 | Success = 0 |
| 2 | 1 | Enumerated extension index |
| 3 | 1 | Page = 0 |
| 4 | 4 | Type = 0x4d4d4445 |
| 8 | 1 | Extension major = 1 |
| 9 | 1 | Extension minor = 0 |
| 10 | 1 | Highest page = 0 |
| 11 | 1 | Reserved, zero |
| 12 | 1 | Allocated transfer command ID C |
| 13 | 1 | Descriptor flags, reserved for future use; zero |
| 14 | 2 | Maximum read words |
| 16 | 2 | Maximum write words |
| 18 | 2 | Maximum executing-command timeout in ms |

All descriptor flag bits are reserved and zero. Operation support is
expressed only by the corresponding maximum word count; at least one
of the read/write maxima must be nonzero.
C must be in 0x80--0x9e, must not collide with the three advertised
base operation IDs, and must not
be assigned to another extension or existing private vendor operation.
The host dispatches by descriptor type and uses C, never the index as
an opcode. Version 1.0 permits one EDMM instance per discovery list.

Maximum read words is zero iff reads are unsupported; otherwise it is
positive and no greater than
`min(65535, floor((DAP_PACKET_SIZE - 8) / 4))`.
Maximum write words is zero iff writes are unsupported; otherwise it
is positive and no greater than
`min(65535, floor((DAP_PACKET_SIZE - 14) / 4))`.
With 64-byte packets these limits are **14 read words** and **12 write
words**. An implementation may advertise smaller limits.

The timeout limit is positive and no greater than 5000. It bounds one
executing command, not time waiting in the firmware queue.
Read-only and write-only implementations are valid; the current tested
probe advertises both. Either direction uses the same command format.

Example with base operations at 0x90--0x92 and this extension at index 1,
C=0x93, reads only, 14 words and a 5000 ms limit:

```text
request:  9f 41 53 44 50 01 00
response: 9f 00 01 00 45 44 4d 4d 01 00 00 00 93 00 0e 00 00 00 88 13
```

Only `[9f,06]` from an absent index's page 0 ends enumeration. Missing
pages, malformed replies and transport failures are not absence of
acceleration. Valid enumeration with no supported EDMM descriptor
selects the existing raw-JTAG fallback.

## C: ASDP_EDM_TransferBlock

Request, fourteen meaningful header bytes, followed by write data only:

| Offset | Size | Field |
| --- | --- | --- |
| 0 | 1 | Advertised command C |
| 1 | 1 | Flags: bit 0 WRITE (0=read, 1=write); other bits zero |
| 2 | 2 | Host transaction tag |
| 4 | 1 | Single TAP IR length, 4--32 bits |
| 5 | 1 | Reserved, zero |
| 6 | 4 | Aligned starting bus address |
| 10 | 2 | Word count, 1--advertised limit for this operation |
| 12 | 2 | Timeout in ms, 1--advertised timeout limit |
| 14 | 4 * count for writes only | Numeric data words, little endian |

Read request length is 14; write length is `14 + 4 * count`.
Reject truncated write data before any execution. Extra transport
padding is ignored, not interpreted as more data. Unsupported operation
returns status 03 without wire work. Request flags=0 selects reads and
flags=1 selects writes. Descriptor flags stay zero in either case;
the selected operation is supported iff its maximum word count is
nonzero.

Reject an unaligned address or an address range overflowing the 32-bit
bus address space. Compute this check without integer wraparound.
Invalid requests perform no wire operations.

The tag is opaque, echoed unchanged, and unique among the host's
outstanding requests. It may wrap after earlier requests are drained.
It is not permission to reorder execution or responses.

Requires an ASDP-owned, synchronized connection at TAP_IDLE, at a
completed logical-clock boundary. The host must first perform ordinary
connection, qualified initial IR selection, target identification and
EDM setup. Do not hide a reset, initial dummy scan, or CPU examination
inside this command.

### Response

Every response to C has this eight-byte header, including failures:

| Offset | Size | Field |
| --- | --- | --- |
| 0 | 1 | Advertised command C |
| 1 | 1 | Status |
| 2 | 2 | Echoed tag |
| 4 | 2 | Number of completely transferred words |
| 6 | 1 | Failed phase: 0=none, 1=issue, 2=completion |
| 7 | 1 | Echoed request flags |
| 8 | 4 * completed for reads only | Valid read data, in address order |

This is an explicit exception to the base ASDP failure-only two-byte
layout, necessary to report partial results without success-shaped
fallbacks. The meaningful length is `8 + 4 * completed` for reads and
exactly 8 for writes.
No fabricated, stale or zero-filled unread words. The host validates the
header, flags, tag, length, completed count and phase before consuming data.
For a malformed request missing either tag byte, echo tag zero.
If flags are missing, echo zero; otherwise echo the supplied byte even
when reserved bits make it invalid.

| Status | Meaning |
| --- | --- |
| 00 | Success; completed=requested count, phase=0 |
| 01 | Malformed request/invalid fields; completed=0, phase=0 |
| 02 | Wrong owner, not IDLE/synchronized, or canceled after an earlier execution fault; completed=0, phase=0 |
| 03 | Read/write operation not supported; completed=0, phase=0 |
| 04 | Waveform/execution/cleanup fault; valid completed prefix |
| 05 | EDM acknowledgement timeout; valid completed prefix, failed phase=1 or 2 |

For status 04, phase is the interrupted phase, or zero for a setup or
cleanup fault. `completed` may equal the requested count only with phase
zero, when all words completed but cleanup failed. The host must preserve
the reported data/count and return an error, not success. For status 05,
completed is less than requested. A completed word is one for which the
memory operation was acknowledged; omit the interrupted read word even
if provisional data looks valid. Partial completion does not make the
request successful.
For writes, the interrupted word may already have changed memory even
though it is not counted. Completed writes report EDM acknowledgement,
not independent readback verification. Do not retry after uncertain
effects or promise rollback.

### IR4 target transaction

This is the reference path used by IR4 implementations. The FAST
alternative must preserve this section's externally visible behavior.
Reuse the existing serializer and TAP tracking. Do not build a second
wire engine. Select IR4 using the supplied IR length, with upper bits
zero, and end at IDLE. Select once per block, not per word.

For each consecutive address A, in ascending order:

1. Let W=0 for reads, or 0x40000000 for writes. Let D=0 for reads,
   or the corresponding numeric write data word.
2. Issue phase: shift DR64, TDI bits 0--31 D, bits 32--63
   `(A >> 2) | W | 0x80000000`.
3. End at IDLE and emit 20 logical RUNTEST/IDLE clocks.
4. Inspect TDO bit 63. If zero, repeat this same phase until it
   acknowledges or the command deadline expires.
5. Completion phase: shift DR64, TDI bits 0--31 D, bits 32--63
   `(A >> 2) | W`, followed by the same IDLE clocks/ACK test.
6. After completion ACK, count the word completed; for reads append the
   low 32 captured TDO bits. Advance A by four.

This matches `edm_transfer()` and `memory_transfer()` in
`src/target/nds32_jtag.c`: IR4, 32 data bits plus a 32-bit header,
header bit 31 issue/ACK, header bit 30 write flag. Use the existing
LSB-first packing. Serialize captured numeric words little endian;
the host applies the existing target-endianness buffer conversion for
both read and write buffers.

The timeout covers the entire executing block, including IR selection,
clock generation, RUNTEST and all ACK retries. Check it even when ACKs
succeed; low requested clocks must not bypass the deadline. Do not mask
USB interrupts for the whole command. USB reset/disconnect must retain
the existing bounded abort and output-release behavior.

On success leave TAP_IDLE with IR4 selected. No target-side fast-memory
or auto-increment assumption is made: each word carries its own address.

### Faults and queued commands

On an execution fault or timeout, perform only the bounded cleanup
described below when the transport and TAP remain usable, then release
outputs, invalidate TAP and latch the connection unusable until an
explicit nonzero ASDP_Clock recovers it. This is the base clock command,
not transfer command C.
Already queued block transfers return status 02 without executing wire work.
Raw commands also respect the existing unusable-connection check.
Discovery and zero-frequency base ASDP_Clock remain available. Validation errors do not
invalidate an otherwise usable connection.

The host drains every submitted response before recovery or changing
mode. After a transport error or USB reset, it cannot assume whether
requests executed; abort the operation, reset/drain the transport using
its existing recovery mechanism, then reconnect. Do not silently retry
an entire block or return success after a partial/failing response.

## Host pipelining and OpenOCD integration

Use standard DAP_Info packet count as the credit limit. A credit is
consumed by a submitted command and released only when its response is
consumed. Count all outstanding commands sharing that queue.

For this probe, up to 16 block commands can be submitted before fetching
responses: at 14 words each, that is up to 896 bytes of useful read data
per window. Execution and responses remain FIFO. Reserve storage so
that every accepted request can eventually publish its response without
overwriting an unread response or deadlocking a full request ring.

On USB control, EP0 transfers themselves are serial: queue depth 16 is
not 16 concurrent USB transactions. Submit a bounded window of OUT
requests, then drain IN responses, optionally using a sliding window.
Do not place an IN that may wait for execution ahead of OUTs that should
be pipelined. Retain backpressure and the advertised credit bound.

Pipeline all bulk bus reads. Flush/drain before
raw JTAG, CPU/register accesses, writes, clock changes, reconnect, or
disconnect. A queued later read may already have executed by the time
the host observes an earlier error; do not promise rollback.
Write pipelining uses the same format and queue. Retain FIFO ordering,
never mix operations without an explicit host ordering
policy, and report uncertain/partial write effects rather than retrying.

Use optional adapter acceleration hooks from the NDS32 JTAG
bulk bus-read/write paths. Gate each direction by its advertised maximum
word count. Do not expose the private CMSIS-DAP backend structure
directly to target code. Other adapters, absent capability, unsupported
chains and access modes retain the current path. Runtime failures are
errors, not reasons to silently fall back and reread.

Before offload, flush ordinary JTAG work. After success, reconcile host
TAP state and its cached IR with actual IDLE/IR4; after failure invalidate
that state. The hook must use a real multi-command submit/collect path:
calling current synchronous `cmsis_dap_xfer()` per block does not exploit
the packet-count window.

Host response timeouts must allow for queued execution ahead of the
response being awaited: sum the remaining outstanding command budgets
plus transport allowance, rather than reusing one block's deadline as
the entire window deadline. Firmware starts each deadline when that
command begins execution.

## SBAR relationship and cleanup

SBAR is NDS32 EDM miscellaneous register 1. The legacy AICE bulk path
sets it to the aligned starting address for reads (address OR 1 for
writes), then sends adapter FASTREAD/FASTWRITE commands for up to 256
words. The BP1048B2 fast-memory scans have now been characterized in the
[wire observations](../../docs/wire-protocol.md#sbar-and-fast-word-memory).
The tested probe uses the guarded FAST sequence specified in the separate
handoff. Its timeout cleanup has an outstanding firmware issue documented
there; the host handles the resulting failure and valid prefix.

SBAR is clobbered by an executed EDMM block; its previous and resulting
values are not part of the EDMM contract. Before every FAST block the
implementation sets SBAR to the requested address and direction, without
reading or restoring its previous value. A subsequent raw FAST user must
set SBAR explicitly, and a caller that needs its original value must save
and restore it itself. Validation failures and requests canceled before
execution still do no wire work. IR4 implementations remain valid.

The fast implementation must preserve access ordering,
valid-prefix and uncertain-write semantics even on slow ACKs; do not
replay completed words or speculatively issue later memory operations.
An observed ACK-gated 34-bit scan is described in the firmware handoff;
its serializer and failure handling still require implementation tests.
A fault during setup or cleanup
uses status 04, phase 0, with the actual completed prefix. In particular,
cleanup or final IR/TAP reconciliation may fail after every word completed,
so status 04 with `completed=count, phase=0` is valid and still an error.
SBAR being changed is not itself a failure.

The ordinary command deadline includes SBAR setup, transfer and final
IR/TAP reconciliation.
After a deadline or execution fault, permit at most 1000 ms of additional
bounded cleanup before returning the error; canceled queued requests do
no cleanup. An abort/reset must not wait for this budget if the transport
or TAP is no longer usable. A usable TAP is not by itself proof that an
unacknowledged bus operation can safely be disturbed by rewriting SBAR.
If necessary safe cleanup cannot be completed, report cleanup failure.
Do not restore SBAR. The host transport allowance must include this
single cleanup budget. No retries of uncertain memory operations are
allowed during cleanup.

## Firmware agent acceptance tests

- Build/test using the firmware workspace's existing tools; preserve
  ordinary SWD/JTAG, and migrate magic-routed 0x9f discovery and the
  merged clock operation together with the host. Keep draft version 1.0.
- Test discovery, packet-size limits, exact request/response layouts,
  alignment, address overflow and zero/out-of-range fields. Test an
  alternate extension index and alternate C, read-only/write-only/both
  descriptors, opcode collisions, operation flags and truncated writes.
- Compare one word and a full block against raw EDM reads of known ROM
  and patterned SRAM; test nontrivial high address bits.
- Test delayed ACKs in each phase, timeout after a completed prefix,
  waveform fault, and rejection of later queued requests after failure.
  No writes to invalid peripheral addresses to manufacture faults.
- Submit exactly the advertised number of commands before reading
  results, including 16 on the PY32. Verify FIFO/tag/data correspondence
  and backpressure, then run multiple windows and reset/recovery cases.
- Confirm captured wire transactions match the reference phases,
  requested clock and final TAP/IR state.
- Report throughput separately for synchronous blocks and pipelined
  blocks at the same clock, packet size and memory region. No speculative
  throughput guarantee or claiming a 16-fold gain solely from queue depth.
- If writes are advertised, compare ordinary SRAM readback and test
  partial write completion with a simulated ACK failure. No peripheral
  writes to manufacture faults. A read-only initial implementation
  must reject WRITE with status 03 and maximum write words zero.
- Flash operations are outside this milestone.

## Host regression tests

After configuring and building OpenOCD, run the focused mock-backed
NDS32, ASDP and CMSIS-DAP control tests from the repository root:

```sh
OPENOCD_NDS32_BUILD=/path/to/build \
OPENOCD_ASDP=/path/to/build/src/openocd \
python3 -B -m unittest discover -s testing/nds32 -p 'test_*.py' -v
```

The tests require a C compiler and libusb development files. The
`OPENOCD_NDS32_BUILD` setting may be omitted for an in-tree build;
`OPENOCD_ASDP` must identify the built executable for the USB tests.
