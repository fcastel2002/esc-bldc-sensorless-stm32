# 006 Bidirectional Rotation and Active Braking Tasks

- [x] T001 Firmware: direction-aware ZC polarities in `bldc_driver.c` and aligned handoff in `startup.c`.
- [x] T002 Firmware: 2-stage active braking (`BRAKING` state), stop verification, and BEMF direction sensing in `motor_control.c` and `state_machine.c`.
- [x] T003 Firmware: `SET_DIRECTION` (`0x15`), `GET_STATUS` byte 50, `STOP`/`ESTOP` integration, and `bcdDevice` `0x0202`.
- [x] T004 Protocol & Docs: update `firmware/COMM_PROTOCOL.md` and `Esc.Protocol`.
- [x] T005 Bridge & Web GUI: `SetDirectionAsync`, `/api/bridge/set-direction`, `Home.razor` and `Debug.razor` controls/status.
- [x] T006 Stirrer app: enable `SupportsReverse` when firmware reports direction, add Sentido A / B selection to Basic and per-step Perfil modes (plus Doble sentido), and handle `BRAKING` cleanly in `BridgeStirrerDrive`, `StirEngine`, and `MainViewModel`.
- [ ] T007 Verification: firmware Debug/Release builds, `dotnet test`, Windows GUI publish, ST-LINK flash, and live USB bench tests.
