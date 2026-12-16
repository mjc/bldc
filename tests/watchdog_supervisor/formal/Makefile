# Formal verification suite for timeout.c rolling watchdog supervisor (PR #21).
# Requires:
#   - tlaplus (tlasany, tlc) for TLA+ model checking
#   - cbmc, goto-cc, goto-instrument for C-level bounded model checking & k-induction
#
# Usage:
#   make check          # Run fast exhaustive TLC + CBMC checks
#   make cbmc           # Run all CBMC proofs (CAN_ENABLE=1, CAN_ENABLE=0, k-induction SR poll)
#   make tlc            # Run TLA+ / TLC configs (including burst counterexample checks)

STUBS_INC = -I.. -I../stubs -I../../..
CBMC_FLAGS = --bounds-check --pointer-check --signed-overflow-check --div-by-zero-check --undefined-shift-check
CBMC_UNWIND = --unwind 15 --unwinding-assertions

.PHONY: check cbmc tlc clean

check: cbmc tlc-healthy

cbmc: cbmc-can-on cbmc-can-off cbmc-sr-poll

cbmc-can-on:
	cbmc cbmc_timeout_proof.c $(STUBS_INC) -DCAN_ENABLE=1 $(CBMC_FLAGS) $(CBMC_UNWIND)

cbmc-can-off:
	cbmc cbmc_timeout_proof.c $(STUBS_INC) -DCAN_ENABLE=0 $(CBMC_FLAGS) $(CBMC_UNWIND)

cbmc-sr-poll:
	goto-cc cbmc_sr_poll_proof.c $(STUBS_INC) -DCAN_ENABLE=1 -o /tmp/cbmc_sr_poll.gb
	goto-instrument --k-induction 2 --base-case /tmp/cbmc_sr_poll.gb /tmp/cbmc_sr_poll_base.gb
	cbmc /tmp/cbmc_sr_poll_base.gb --bounds-check --pointer-check --signed-overflow-check
	goto-instrument --k-induction 2 --step-case /tmp/cbmc_sr_poll.gb /tmp/cbmc_sr_poll_step.gb
	cbmc /tmp/cbmc_sr_poll_step.gb --bounds-check --pointer-check --signed-overflow-check
	rm -f /tmp/cbmc_sr_poll.gb /tmp/cbmc_sr_poll_base.gb /tmp/cbmc_sr_poll_step.gb

tlc-healthy:
	tlasany MC_Watchdog.tla
	tlc -workers auto -cleanup -metadir /tmp/tlc-hs -config MC_HealthySingle.cfg MC_Watchdog.tla
	tlc -workers auto -cleanup -metadir /tmp/tlc-hbl -config MC_HealthyBurstLockedTick.cfg MC_Watchdog.tla

tlc-burst-cex:
	tlc -workers auto -cleanup -metadir /tmp/tlc-hb -config MC_HealthyBurst.cfg MC_Watchdog.tla || true
	tlc -workers auto -cleanup -metadir /tmp/tlc-emhb -config MC_ExactMs_HealthyBurst.cfg MC_Watchdog.tla || true
	rm -f MC_Watchdog_TTrace_*.tla MC_Watchdog_TTrace_*.bin

tlc-wedged:
	tlc -workers auto -cleanup -metadir /tmp/tlc-wbnc -config MC_WedgedBurstNoCan.cfg MC_Watchdog.tla
	tlc -workers auto -cleanup -metadir /tmp/tlc-wb -config MC_WedgedBurst.cfg MC_Watchdog.tla
	tlc -workers auto -cleanup -metadir /tmp/tlc-wu -config MC_WedgedUnpaired.cfg MC_Watchdog.tla

tlc: tlc-healthy tlc-wedged tlc-burst-cex

clean:
	rm -rf MC_Watchdog_TTrace_*.tla MC_Watchdog_TTrace_*.bin states
