# Watchdog Supervisor Formal Verification

Formal verification suite for the rolling IWDG supervisor and slow-mode maintenance transitions in [`timeout.c`](../../../timeout.c).

## Artifacts

- [`WatchdogSupervisor.tla`](WatchdogSupervisor.tla) and [`MC_Watchdog.tla`](MC_Watchdog.tla): TLA+ protocol model of `wdt_supervisor_thread` (1 ms period), channel heartbeats (`THREAD_MCPWM` 10 ms, `THREAD_CANBUS` 25 ms, `timeout_thread_timestamp` 20 ms), two-step `wdt_publish()`, `chSysGetStatusAndLockX()`-serialized `wdt_channels_healthy()`, ISR preemption between timestamp load and system-time read, non-renewable `wdt_recovering` / `wdt_recovery_baseline` windows, `IWDG->SR` stuck faults, and hardware `IWDG` countdown timers in fast (`12–33 ms`) and slow modes.
- [`cbmc_timeout_proof.c`](cbmc_timeout_proof.c): CBMC harnesses directly including `../../timeout.c` (with host stubs from `../test_stubs.h`) for both `CAN_ENABLE=1` and `CAN_ENABLE=0`, proving:
  - 32-bit `systime_t` wraparound across all $2^{32}$ starting ticks (`wdt_channels_healthy`, `wdt_supervisor_sleep_step`, `chVTTimeElapsedSinceX`),
  - `timeout_feed_WDT(uint8_t)` bounds across all `0..255` indices and channel array bounds,
  - lockless read ordering under ISR preemption between timestamp load and `chVTGetSystemTimeX()`,
  - `wdt_recovering` / `wdt_recovery_baseline` wraparound and exact `last == baseline` coincidence,
  - stale slow-mode admission fail-closed halts and caller lock-state preservation,
  - multi-poll `IWDG->SR` clearing with zero kicks during register reconfiguration.
- [`cbmc_sr_poll_proof.c`](cbmc_sr_poll_proof.c): CBMC bounded unwinding proof (`--unwindset iwdg_wait_sr_clear.0:100001 --unwinding-assertions`) on unmodified `timeout.c` verifying bounded termination of `iwdg_wait_sr_clear()` at `IWDG_SR_POLL_LIMIT` (`100000U`) when `IWDG->SR` stays stuck pre- or post-write, with one pre-loop reload and `chSysHalt("IWDG config timeout")`.

## Running

```sh
make -C tests/watchdog_supervisor/formal cbmc
make -C tests/watchdog_supervisor/formal tlc-healthy
make -C tests/watchdog_supervisor/formal tlc-wedged
make -C tests/watchdog_supervisor/formal tlc-burst-cex
```

Requires `cbmc` and `tlasany` / `tlc`.

## Boundary Findings

TLC model checking identifies two conditions where `NoFalseReset` depends on caller/system guarantees:

1. **Consecutive flash-write bursts when `systime_t` advances during flash (`MC_HealthyBurst.cfg`, `MC_ExactMs_HealthyBurst.cfg`)**: Because `timeout_configure_IWDT()` does not renew `wdt_recovery_start` while `wdt_recovering` is already set, back-to-back flash operations separated by less than a thread's wakeup interval (e.g., `conf_general_store_app_configuration()` immediately followed by `conf_general_store_backup_data()`, or chunked `flash_helper_write_new_app_data()` writes) exhaust the non-renewable `10–25 ms` recovery budget if the system tick advances during flash. Under `MC_HealthyBurstLockedTick.cfg` (`TickAdvancesInFlash = FALSE`, matching STM32F4 ChibiOS with `CORTEX_SIMPLIFIED_PRIORITY TRUE` and `utils_sys_lock_cnt()` masking SysTick via `cpsid i`), `NoFalseReset` holds exhaustively across bursts.
2. **Preemption inside `wdt_publish()` (`MC_HealthySinglePreempt.cfg`)**: If a thread channel (`timeout_thread` or `cancom_read_thread`) is preempted between `chVTGetSystemTimeX()` and `__atomic_store_n` for `>= deadline - period` (`>= 10 ms` for `timeout_thread`), it stores the pre-preemption timestamp, failing closed (conservative, never masking a stall).
