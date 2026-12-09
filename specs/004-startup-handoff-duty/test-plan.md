# 004 Startup Handoff Duty Test Plan

## Local Checks

- [x] `cmake --build --preset Release` (firmware): builds, FLASH 41852 B of 62 KB (65.9 %).
- [x] `dotnet test gui\EscGui\tests\Esc.Tests\Esc.Tests.csproj`: 155 passed, 0 failed.
- [x] `powershell -ExecutionPolicy Bypass -File .\gui\EscGui\publish-gui-win-x64.ps1`: published.
- [x] OpenOCD `program ... verify reset exit` on the bench board: `Verified OK`.

## CI Checks

- [ ] `repo-hygiene`, `gui-build-test`, `protocol-guard`, `ssd-docs`.

## Hardware / HIL Checks

- [ ] Boot over a saved V6 config: `/startup` shows 45 % (migration default).
- [ ] Set the handoff duty to 20-30 %, start at 500 rpm and log speed and duty:
      lower peak than with 45 %, no stall/restart loop.
- [ ] Save to flash, power cycle, value persists.

## Regression Areas

- Flash config migration (V2-V6 -> V7).
- Startup handoff and `RUNNING` -> `CLOSEDLOOP` transition.
- GUI connect sequence (reads `0x15`).

## Results

2026-12-06: local checks above passed; hardware checks pending (bench on ST-Link
during development, no USB).
