# 006 Bidirectional Rotation and Active Braking Test Plan

## Automated Checks

- [x] Firmware Debug build: `cmake --preset Debug -DESC_BUILD_CODE_DOCS=OFF && cmake --build --preset Debug` (56,332 B / 62 KB Flash)
- [x] Firmware Release build: `cmake --preset Release -DESC_BUILD_CODE_DOCS=OFF && cmake --build --preset Release` (43,908 B / 62 KB Flash)
- [x] GUI build & tests: `dotnet test gui\EscGui\tests\Esc.Tests\Esc.Tests.csproj` (219 passed, 0 failed)
- [x] Windows GUI publish: `gui\EscGui\publish-gui-win-x64.ps1` and `gui\EscGui\publish-agitador.ps1 -Runtime win-x64`

## Hardware Bench Checks (ST-LINK Flash + USB HID)

- [x] Flash Release build via OpenOCD / ST-LINK (`Verified OK`, reset).
- [ ] `GET_STATUS` returns 51 bytes with direction and braking fields.
- [ ] Start in Forward (`0`), verify `CLOSEDLOOP`, stable RPM, and `sensed_direction = Forward`.
- [ ] Command `STOP`, verify `BRAKING` transition (`ShortCircuit` -> `DcHold` -> `VerifyStop` -> `IDLE`) and safe INA219 bus current.
- [ ] Set Reverse (`1`) in `IDLE` and `RUN`, verify `CLOSEDLOOP`, stable RPM, and `sensed_direction = Reverse`.
- [ ] Command live reversal via `SET_DIRECTION` while in `CLOSEDLOOP`, verify automatic brake, stop, and re-lock in opposite direction.
- [ ] Verify `ESTOP` immediately cuts power stage from both `CLOSEDLOOP` and `BRAKING`.
