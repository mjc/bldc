# Formal verification suite for timeout.c rolling watchdog supervisor (PR #21).
# Requires:
#   - tlaplus (tlasany, tlc) for TLA+ model checking
#   - cbmc for C-level bounded model checking
#
# Usage:
#   make check          # Run fast exhaustive TLC + CBMC checks
#   make cbmc           # Run all CBMC proofs (CAN_ENABLE=1, CAN_ENABLE=0, bounded SR poll)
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
	cbmc cbmc_sr_poll_proof.c $(STUBS_INC) -DCAN_ENABLE=1 $(CBMC_FLAGS) --unwindset iwdg_wait_sr_clear.0:100001 --unwinding-assertions

tlc-healthy:
	tlasany MC_Watchdog.tla
	tlc -workers auto -cleanup -metadir /tmp/tlc-hs -config MC_HealthySingle.cfg MC_Watchdog.tla
	tlc -workers auto -cleanup -metadir /tmp/tlc-hbl -config MC_HealthyBurstLockedTick.cfg MC_Watchdog.tla

tlc-burst-cex:
	@set -eu; \
	out=$$(mktemp); \
	trap 'rm -f "$$out" MC_Watchdog_TTrace_*.tla MC_Watchdog_TTrace_*.bin' EXIT; \
	for spec in "MC_HealthyBurst.cfg:/tmp/tlc-hb" "MC_ExactMs_HealthyBurst.cfg:/tmp/tlc-emhb"; do \
		cfg=$${spec%%:*}; \
		meta=$${spec#*:}; \
		rc=0; \
		tlc -workers auto -cleanup -metadir "$$meta" -config "$$cfg" MC_Watchdog.tla >"$$out" 2>&1 || rc=$$?; \
		cat "$$out"; \
		if [ "$$rc" -ne 12 ]; then \
			echo "ERROR: $$cfg exited with $$rc (expected 12 for NoFalseReset violation)" >&2; \
			exit 1; \
		fi; \
		if ! grep -Fq "Error: Invariant NoFalseReset is violated." "$$out"; then \
			echo "ERROR: $$cfg exited with 12 without expected NoFalseReset violation message" >&2; \
			exit 1; \
		fi; \
	done

tlc-wedged:
	tlc -workers auto -cleanup -metadir /tmp/tlc-wbnc -config MC_WedgedBurstNoCan.cfg MC_Watchdog.tla
	tlc -workers auto -cleanup -metadir /tmp/tlc-wb -config MC_WedgedBurst.cfg MC_Watchdog.tla
	tlc -workers auto -cleanup -metadir /tmp/tlc-wu -config MC_WedgedUnpaired.cfg MC_Watchdog.tla

tlc: tlc-healthy tlc-wedged tlc-burst-cex

clean:
	rm -rf MC_Watchdog_TTrace_*.tla MC_Watchdog_TTrace_*.bin states
