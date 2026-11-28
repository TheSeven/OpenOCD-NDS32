# Firmware agent prompt: EDMM may clobber SBAR

This is a change to the existing SBAR/FAST implementation or its
in-progress handoff. It supersedes the earlier requirement to save and
restore SBAR for each EDMM block. Read the updated
[EDMM specification](asdp-edm-block-read.md) and
[FAST implementation handoff](asdp-firmware-fast-memory-agent-prompt.md).

## Required change

- Treat NDS32 EDM miscellaneous register 1 (SBAR) as clobbered by an
  executed EDMM block. The caller must not rely on its previous or
  resulting value, including after an execution failure.
- Before **every** FAST block, set SBAR to the requested aligned start
  address for reads, or that address OR 1 for writes, using the existing
  acknowledged misc-register write handshake. Do not rely on the value
  left by an earlier block, even for consecutive blocks.
- Remove the per-block SBAR save/read and restore/write, including on
  error. A caller that needs SBAR for a subsequent raw FAST operation
  must explicitly set it; a caller that wants its old value must save
  and restore it itself. Invalid, unsupported and canceled-before-
  execution requests must still perform no target wire operations.
- This changes the SBAR preservation contract only: keep ASDP and EDMM
  version 1.0, discovery, command IDs, request/response layouts, limits,
  ordering, target endianness and advertised FIFO credits unchanged
  (16 on the current probe). Do not add a flag or opcode. Existing IR4
  implementations remain valid.

## Retain safety and failure semantics

- Keep the ACK-gated 34-bit FAST sequence, its acknowledged-prefix
  accounting, deadlines, side-effect and interrupted-write rules. Never
  issue a later word before the previous ACK is recorded, or retry an
  uncertain memory operation. Do not silently fall back after an access.
- The normal deadline still covers SBAR setup, transfers and final
  IR4/TAP_IDLE reconciliation. On success leave IR4 selected and
  TAP_IDLE; SBAR need not have any particular value.
- A usable TAP does not prove that a pending bus operation has stopped.
  Do not rewrite SBAR or otherwise disturb an in-flight operation just
  because preservation is no longer required. After a fault or deadline,
  retain the existing maximum 1000 ms bounded **safe** cleanup, including
  clearing a partially shifted guarded DR when the transport and TAP
  state are known. Do not attempt cleanup through an unusable or unknown
  transport/TAP; release outputs and report uncertainty as before.
  A later TAP reset may pass through UPDATE_DR with partial contents;
  investigate and test that recovery path rather than assuming it safe.
- Continue to cancel queued requests after an execution failure and
  require explicit recovery. A memory ACK timeout is status 05 with its
  valid prefix and phase 1 or 2; SBAR setup or cleanup/reconciliation
  fault is status 04, phase 0, with its valid prefix. The already-defined
  status 04, phase 0, completed=count remains valid if all words
  completed but final reconciliation/cleanup fails or misses its
  deadline. Preserve all completed read data. Do not report a failure
  merely because SBAR differs from its pre-block value.

## Tests

- Verify exact wire/mock sequences: no SBAR read before or restore after
  a block; one acknowledged SBAR setup per executed FAST block. Test
  different initial SBAR values, consecutive unrelated addresses, both
  read and write modes, and transitions to raw JTAG. Confirm a raw FAST
  caller can explicitly set SBAR before using it.
- Test validation and canceled requests do no wire work; test setup
  failure, delayed ACK, partial and full-prefix failures, timeout,
  cancellation, partial-shift cleanup, reset/disconnect and final
  IR4/IDLE reconciliation. Check correct prefix/data, no duplicate or
  speculative access, bounded cleanup and queued cancellation.
- Run existing firmware tests and the prior FAST acceptance tests. For
  hardware tests, compare ROM and backed-up SRAM, and verify SRAM is
  restored. The **test harness** may save and restore SBAR to preserve
  its environment; that must not become a per-block firmware operation.
  Compare throughput at the same clock and workload; report results.
  Do not modify flash, protection, OTP or fuses.

## Integration feedback: timeout cleanup

The connected FAST firmware passed normal ROM/SRAM tests, but a
full-window timeout reproduced a cleanup problem. At requested 100 kHz,
submit 16 FIFO read blocks of 14 ROM words, each with a 25 ms timeout.
The first response was status 04, phase 0, completed=10 after about
1067 ms; its data prefix was correct, the other 15 requests returned
status 02, and reconnect/read recovered. The existing read-integration
test expects status 05 and therefore fails this case.

The 24 MHz debug-wire capture
`build/debug/asdp-fast-firmware-full-queue-timeout-long.sr` and its
`-decode.log` show a 41-bit DR frame during cleanup whose first 33
captured bits contain ACK=1 and the next ROM word, `0x208442a8`.
Afterward the probe sent 506 issue=0 DR34 polls, all with ACK=0, until
the approximately 1000 ms cleanup budget expired. This suggests cleanup
consumes or overlooks the pending ACK while clearing the partial shift
and then waits for the same ACK again; verify the firmware state machine
rather than assuming that diagnosis. A two-request timeout interrupted
at a different boundary returned status 05 promptly.

Full-window SRAM write timeouts at 23 and 26 ms also returned status 04
after approximately 1 second; 24 and 25 ms returned status 05 promptly.
In each case the reported completed prefix was correct, at most the
single interrupted word changed, and all later words and queued blocks
remained untouched. SRAM and SBAR were restored by the test harness.

Fix and test cleanup around every guarded-scan interruption point. Account
for an ACK observed during shift-register clearing without requiring it
to be presented a second time; do not retry an access or fabricate read
data. If a valid result cannot be reconstructed, preserve the known
prefix and interrupted-word uncertainty. Return status 05 when timeout
cleanup actually succeeds; retain status 04 for genuine cleanup faults.
Do not merely relabel the current failed cleanup as success. Include
FIFO-load and side-effect-counting regressions and repeat hardware tests
only with exclusive access and backed-up SRAM.
