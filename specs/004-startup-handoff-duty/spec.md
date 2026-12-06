# 004 Startup Handoff Duty

Status: Implemented

## Problem

When the open-loop SPWM startup ends, `update_pwm_startup_foc()` loads a fixed
six-step duty of 45 % of ARR and the state becomes `RUNNING`. `RUNNING` never
changes that duty (the RPM PI only runs in `CLOSEDLOOP`), and on entering
`CLOSEDLOOP` the PI integrator is seeded with it (bumpless transfer).

On the bench (12.3 V bus, 2 pole pairs) the startup ends at about 278 rpm, while
45 % duty settles near 2550 rpm (load curve of 2026-11-26). The motor therefore
accelerates hard (about 3200 rpm/s with $\tau \approx 0.71$ s) until the
zero-crossing consistency check hands over to the PI, which then has to remove
about 28 duty points while the L298N bridge cannot brake. A first-order model
built from the identified plant predicts a peak of about 1000 rpm for a 500 rpm
setpoint. The effect is worst at low setpoints.

## Objective

Make the handoff duty a configurable, persisted parameter that the GUI can read,
change in RAM, reset and save to flash, keeping the historical 45 % as default.

## Scope

In scope:

- Firmware: config param `0x15 STARTUP_HANDOFF_DUTY` (`uint16` permille of the
  active ARR, `50..1000`, default `450`), IDLE-only like the other startup
  params; `update_pwm_startup_foc()` uses it.
- Persistence: `ESCparams` V7 with the same 68-byte layout as V6; the V6
  reserved half-word becomes `startup_handoff_duty_permille`. V6 blocks are
  read with the V6/V7 block size and CRC and migrated with `450`; older
  migrations start from defaults.
- GUI: `ConfigParam.StartupHandoffDuty`, percent codec (x10 on the wire),
  `StartupConfiguration.HandoffDutyPercent`, a row on the `/startup` page and
  the `STARTUP_HANDOFF_DUTY` HTTP alias.
- Tests and docs.

Out of scope:

- Choosing the handoff duty automatically from the setpoint (feed-forward).
- The `CLOSEDLOOP` -> `RUNNING` fallback, which keeps the last PI duty.
- PI gain changes.

## Affected Subprojects

- Firmware: Yes
- GUI/Bridge: Yes
- Protocol: Yes
- PIL/HIL/Simulink: No
- Docs/CI: Yes (docs)

## Protocol Impact

Frame layout and opcodes are unchanged. `GET_CONFIG`, `SET_CONFIG`,
`RESET_CONFIG` and `SAVE_CONFIG` accept the new param `0x15`. The persisted
config moves from V6 to V7 without changing size. The GUI reads `0x15` while
connecting, so the new GUI needs this firmware (older firmware answers
`UNKNOWN_PARAM` and the connection fails).

## Acceptance Criteria

- With no change, the handoff duty stays at 45 % after flashing over a V6
  config.
- The `/startup` page shows the active value and applies, resets and saves it.
- Values outside `50..1000` permille are rejected; writes outside `IDLE` return
  `INVALID_STATE`.
- A lower value reduces the overshoot after startup at low setpoints (hardware
  check).

## References

- `firmware/COMM_PROTOCOL.md` (config params, flash versions).
- `docs/PROJECT_FLOW.md` (startup handoff).
- `simulacion_agitador/guia_estudio_identificacion.md` (identified $K$, $\tau$).
