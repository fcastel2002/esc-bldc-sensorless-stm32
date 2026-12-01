# 003 Step Response Identification Tasks

## Tasks

- [x] T001 Create `feat/003-step-response-identification` from `main`.
- [x] T002 Firmware: `step_response.c/.h`, ISR hook in `pi_control()`, main-loop process, opcode `0x61` handler, STOP/ESTOP abort and opcode whitelist.
- [x] T003 GUI protocol: constants, enums, `StepResponseModels.cs`, start payload and status/sample decoders.
- [x] T004 Bridge: start/abort/refresh/poll, snapshot, worker poll, HTTP endpoints, CSV export.
- [x] T005 `StepResponseAnalysis`: FOPDT fit, tau 63 %, J/B estimate, PI suggestion.
- [x] T006 `/escalon` page and navigation entry.
- [x] T007 Protocol and analysis tests.
- [x] T008 `COMM_PROTOCOL.md`, `AGENTS.md`, `GUI_AGENT_CONTEXT.md`, `PROJECT_FLOW.md`.
- [x] T009 Firmware Debug/Release builds, GUI build/tests, Windows publish.
- [ ] T010 Bench validation: steps up and down at low, mid and high speed, motor alone and with stir bar in water (user).
