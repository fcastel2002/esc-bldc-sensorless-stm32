# 004 Startup Handoff Duty Tasks

## Tasks

- [x] T001 Firmware: param `0x15`, getter/setter with limits, get/set/save/reset in `comm_protocol.c`, use it in `startup.c`.
- [x] T002 Firmware: `ESCparams` V7 in the V6 reserved half-word, V6 -> V7 migration, signature updates.
- [x] T003 GUI: protocol constant and codec, bridge startup snapshot, `/startup` row, HTTP alias.
- [x] T004 Tests: protocol round trip and wire units, bridge connect and set, startup page markup.
- [x] T005 Docs: `COMM_PROTOCOL.md`, `PROJECT_FLOW.md`, agent context files.
- [ ] T006 Hardware: start at a low setpoint with several handoff duties and record the overshoot.

## Notes

The change ships as one commit because firmware, GUI and docs must stay in sync.
