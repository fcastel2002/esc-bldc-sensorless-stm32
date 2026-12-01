# 003 Step Response Identification

Status: Implemented

## Problem

The RPM PI is tuned by trial and error. Tuning it analytically needs the
duty -> speed plant, which for a sensorless BLDC driving a magnetic stirrer is
well approximated by a first-order model $K/(\tau s + 1)$ around each operating
point. The motor constants ($R$, $L$, $k_e$, $k_t$) are known, but the rotor,
magnet carrier and stir-bar inertia $J$ and the fluid drag are not.

The existing tools cannot measure $\tau$: telemetry is limited to one sample
every 100 ms (`LOG_RATE`), the bridge polls `GET_STATUS` every 500 ms, and there
is no way to apply an open-loop duty step while BEMF commutation keeps running
(`RUN` always goes through the PI, `SINE_DRIVE` imposes the frequency and
`STEP_TEST` is static).

## Objective

1. Firmware: an open-loop duty step test that captures the speed at a fixed,
   fast rate (2 ms base) into RAM and hands control back to the PI bumplessly.
2. GUI: run the test, fit a first-order-plus-dead-time model, and derive $K$,
   $\tau$, $J = \tau k_t V_{bus} / (R K)$, the total and mechanical damping, and
   PI gains by pole-zero cancellation, in firmware units.

## Scope

In scope:

- Firmware: new `step_response.c/.h`, opcode `0x61 STEP_RESPONSE`
  (`START`, `ABORT`, `GET_STATUS`, `GET_SAMPLES`), a hook at the start of
  `pi_control()`, STOP/ESTOP abort and opcode blocking while active.
- GUI: protocol models and codec, bridge commands/poll/CSV/HTTP endpoints,
  `StepResponseAnalysis` pure helper, `/escalon` page and navigation entry.
- Tests and docs: protocol and analysis tests, `COMM_PROTOCOL.md`, agent docs.

Out of scope:

- Automatic gain scheduling or writing the suggested gains to the MCU (the user
  applies them through the existing config controls).
- Measuring the stir-bar inertia separately (it is two orders of magnitude below
  the rotor; it is computed from geometry, see `design.md`).

## Affected Subprojects

- `firmware/`
- `gui/EscGui/`
- `docs/`, `AGENTS.md`

## Acceptance Criteria

- `START` validates its limits (`|delta| 0.5..20 %`, divider `1..50`,
  `pre_samples <= 64`, settle `<= 30 s`, target inside the active speed range)
  and is accepted only in `IDLE` or `CLOSEDLOOP` with nothing else active.
- The capture holds `u0`, switches to `u1` at a deterministic sample and stores
  256 speed samples; the PI resumes without a duty jump.
- Losing closed loop, an automatic restart, `ABORT`, `STOP` and `ESTOP` end the
  test safely.
- The GUI fit recovers $K$, $\tau$ and dead time from synthetic data, and the
  derived $J$ and $B$ match the analytical model.
- Firmware Debug and Release builds fit in flash; GUI build, tests and Windows
  publish pass.
