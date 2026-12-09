# 005 Stirrer Desktop App Test Plan

## Local Checks

- [x] `dotnet test gui\EscGui\tests\Esc.Tests\Esc.Tests.csproj`: 212 passed.
- [x] `gui\EscGui\publish-agitador.ps1` for win-x64, linux-x64 and osx-arm64.

`StirrerWindowTests` lays out the real window off-screen (Avalonia headless) and
fails when a text does not fit.

## Hardware Checks

- [ ] Start, change level, stop, timer end and unplugging USB mid-run.
- [ ] Linux and macOS: device detection.
