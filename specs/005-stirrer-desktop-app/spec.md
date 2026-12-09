# 005 Stirrer Desktop App

Status: Implemented

## Problem

`Esc.Web` is a developer console for the ESC. The person using the magnetic
stirrer needs a simple program without firmware concepts.

## Objective

A cross-platform desktop app (Windows, Linux, macOS) for the stirrer user, built
on the existing `Esc.Bridge`.

## Scope

In scope:

- `Esc.Stirrer`: UI-free logic. `StirEngine` runs a `StirProgram` (segments of
  speed, duration and direction, cycles, time limit) over `IStirrerDrive`.
- `Esc.Stirrer.Desktop`: Avalonia UI, hosting the bridge in-process (no HTTP).
- Basic mode (5 levels), staircases, alternating direction, timer, liquid list
  with viscosity and density, live speed and remaining time, demo mode.

Out of scope, with the seam left for it:

- Reverse rotation in the firmware: `BridgeStirrerDrive` reports
  `SupportsReverse = false`, so the mode can only be started in demo mode. Set it
  and send the direction in `StartAsync` when the opcode exists.
- Decoupling limit: `DecouplingModel.MaxRpm` returns `null` until the Simulink
  model exists. The engine already caps the speed with whatever it returns.
- A stop timer or host watchdog in the firmware (see Risks).

## Affected Subprojects

- Firmware: Yes (`bcdDevice` carries the firmware version)
- GUI/Bridge: Yes (new projects; the bridge itself is unchanged)
- Protocol: No
- PIL/HIL/Simulink: No
- Docs/CI: Yes

## Protocol Impact

None. The firmware version comes from the USB `bcdDevice`.

## Design Notes

- The countdown starts at the first `CLOSEDLOOP`; reversal pauses count.
- `STOP` falls back to `ESTOP`. A stop that cannot be confirmed stays pending and
  is sent on reconnection.
- Abrupt speed-ups decouple the bar, so when the ESC has `SPEED_RAMP = 0` the app
  sets 300 rpm/s in RAM before `RUN`; it never sends `SAVE_CONFIG`.
- Levels default to 500/850/1200/1600/2000 rpm, between the stable floor (about
  400 rpm) and the lowest decoupling speed measured (about 2050 rpm, in air).
- Pausing sends `STOP` and freezes the timer until the motor is back in
  `CLOSEDLOOP`. A lost link does not end a paused program.
- Reversal and resuming wait a fixed time because the firmware reports 0 rpm right after
  `STOP`, while the motor is still coasting.

## Risks

- The firmware has no host watchdog in `RUNNING`/`CLOSEDLOOP`: if the PC hangs or
  the USB cable is unplugged, the motor keeps turning past the timer.
- Do not run `Esc.Web` at the same time: both read the same HID device.

## Acceptance Criteria

- Timer, staircase, alternation and link loss behave as in `StirEngineTests`.
- No text is clipped in any mode, at the default and minimum window size.
