# 003 Step Response Identification Test Plan

## Local Checks

- [x] From `firmware/`: `cmake --preset Debug -DESC_BUILD_CODE_DOCS=OFF` and `cmake --build --preset Debug` (57.9 KB text)
- [x] From `firmware/`: `cmake --preset Release -DESC_BUILD_CODE_DOCS=OFF` and `cmake --build --preset Release` (51.4 KB text)
- [x] `step_response.c`, `comm_protocol.c`, `motor_control.c`, `state_machine.c` compiled with `-Wall -Wextra`: no warnings.
- [x] From repo root: `dotnet build gui\EscGui\src\Esc.Web\Esc.Web.csproj`
- [x] From repo root: `dotnet test gui\EscGui\tests\Esc.Tests\Esc.Tests.csproj` (153 passed)
- [x] Windows GUI publish: `powershell -ExecutionPolicy Bypass -File .\gui\EscGui\publish-gui-win-x64.ps1`
- [x] GUI rendered without a device: `/escalon` loads without console errors.

## Automated Coverage

- `StepResponseProtocolTests`: opcode/commands, exact `START` wire shape (signed delta), 31-byte status decode and length check, sample batch decode and count check, sample timing relative to the step, FOPDT fit on clean and noisy synthetic data (up and down steps), insufficient-data guards, $J$/$B$/PI against the analytical model, page and navigation wiring.

## CI Checks

- [ ] `repo-hygiene`
- [ ] `firmware-debug`
- [ ] `gui-build-test`
- [ ] `protocol-guard`
- [ ] `ssd-docs`

## Hardware Checks (manual)

- [ ] `START` from `IDLE` reaches the operating point, captures 256 samples and returns to closed loop without a speed bump.
- [ ] `START` from `CLOSEDLOOP` at the current speed.
- [ ] `ABORT` during capture: the PI resumes from the held duty.
- [ ] `STOP` and `ESTOP` during capture stop the motor; state `ABORTED`, reason `STOPPED`.
- [ ] A 20 % down step at low speed: stall or lost BEMF ends the test with `MOTOR_LOST` and the motor stopped.
- [ ] `SET_CONFIG PWM_FREQ` during capture returns `INVALID_STATE`.
- [ ] Repeated +/-5 % steps at the same point give $\tau$ within 10 %.
- [ ] Motor alone vs stir bar in water at 3 speeds: compare $J$ and $B$.
