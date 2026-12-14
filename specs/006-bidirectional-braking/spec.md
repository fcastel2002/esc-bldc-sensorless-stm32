# 006 Bidirectional Rotation and Active Braking

Status: In Progress

## Problem

The ESC can only spin in one direction (`direction = 0`) because six-step
commutation hardcodes forward zero-crossing polarities, the binary protocol has
no command to set or report rotation direction, and `STOP` only disables the
power stage (freewheel coasting). As a result, the Stirrer desktop app blocks
the alternating-direction mode (`SupportsReverse = false`) and relies on fixed
coast-down pauses.

## Objective

Enable reliable bidirectional rotation, live reporting of commanded and
BEMF-sensed rotation direction, and controlled active braking in the ESC
firmware, wired end-to-end through the binary protocol, bridge, `Esc.Web`, and
`Esc.Stirrer`.

## Scope

In scope:

- Firmware:
  - Direction-aware six-step ZC capture polarities in `bldc_driver.c` (works
    with both `ESC_ZC_SAMPLED=1` and TIM2 edge capture).
  - Phase-aligned SPWM -> `RUNNING` handoff in `startup.c` for both directions.
  - BEMF 3-phase sequence tracking to distinguish rotation direction (`Unknown`,
    `Forward`, `Reverse`) during active six-step operation and stop
    verification.
  - New `BRAKING` (`13`) state implementing 2-stage L298N active braking:
    three-phase low-side short (`EN=1, IN=0`) followed by bounded low-duty DC
    hold (`POS_INIT`, 18 % duty) and passive comparator stop verification,
    with bounded retry if motion persists.
  - `STOP` from spinning states enters `BRAKING`; `ESTOP` immediately cuts all
    three enables and returns to `IDLE` without injecting bus current.
  - New opcode `SET_DIRECTION` (`0x15`, `uint8 0=Forward, 1=Reverse`), accepted
    in `IDLE`, `FOC_STARTUP`, `RUNNING`, `READY`, `CLOSEDLOOP`, and `BRAKING`.
    Requesting the opposite direction while spinning automatically executes
    `BRAKING` -> direction switch -> `foc_startup()`.
  - Extend `GET_STATUS` to 51 bytes (byte `50` packs commanded direction,
    target direction, reverse-pending flag, BEMF-sensed direction, and active
    brake stage).
  - Bump USB `bcdDevice` to `0x0202` (`2.02`).
- Protocol & GUI/Bridge/Stirrer:
  - Update `firmware/COMM_PROTOCOL.md`, `Esc.Protocol`, `Esc.Bridge`,
    `BridgeEndpointMapper`, and `Esc.Web` (`Home.razor`) with direction
    selection, reversal, and live direction/braking status.
  - Update `Esc.Stirrer` (`BridgeStirrerDrive`, `StirEngine`, `IStirrerDrive`,
    `StirProgram`, `StirrerSettings`) and `Esc.Stirrer.Desktop` (`MainWindow`,
    `MainViewModel`, `StaircasePreview`) to enable `SupportsReverse`
    automatically when the connected firmware reports direction status (51+
    byte `GET_STATUS`), allow selecting Sentido A / Sentido B in Basic mode and
    per-step in Perfil (staircase) profiles as well as Doble sentido, show
    braking state cleanly, and wait for braking to complete before re-launching.

Out of scope:

- Persisting default rotation direction in flash (`ESCparams` stays V7).
- Absolute physical CW/CCW calibration (direction is reported consistently as
  Sentido A / Forward vs Sentido B / Reverse relative to motor wiring).

## Affected Subprojects

- Firmware: Yes
- Protocol: Yes (`SET_DIRECTION` `0x15`, `AppState` `13 = BRAKING`, `GET_STATUS` byte 50)
- GUI/Bridge: Yes (`Esc.Protocol`, `Esc.Bridge`, `Esc.Web`, `Esc.Stirrer`, `Esc.Stirrer.Desktop`)
- PIL/HIL/Simulink: No
- Docs/CI: Yes (`firmware/COMM_PROTOCOL.md`, `specs/006-bidirectional-braking/`)

## Protocol Impact

- New opcode `0x15 SET_DIRECTION` (request: `uint8 direction`, response: echoed `uint8 direction`).
- New `app_state` enum value `13` (`BRAKING`); values `0..12` unchanged.
- `GET_STATUS` payload grows from 50 to 51 bytes; legacy 10..50-byte payloads
  remain supported with `Direction = null`.

## Acceptance Criteria

- Both firmware `Debug` and `Release` builds succeed within the 62 KB flash budget.
- Unit tests cover `SET_DIRECTION`, `BRAKING` state decoding, `GET_STATUS` byte
  50 decoding and legacy compatibility, `EscBridgeService.SetDirectionAsync`,
  `BridgeStirrerDrive` reverse support and legacy fallback, `StirEngine`
  braking/reversal coordination, and `StirrerWindowTests`.
- Bench verification on STM32 + L298N + BLDC motor confirms forward start/lock,
  reverse start/lock, BEMF direction distinction, active braking stop, and
  live reversal from closed loop without excessive bus current.
