# Multi-bus / Portable BMS - Build Plan

Goal: one firmware, one repo, runs on LilyGo T-CAN485 (1 CAN), T-2CAN (2 CAN), generic
ESP32 + SPI-CAN (N CAN), and ESP32-P4-Nano. BMS logic stays MCU-agnostic; all platform
divergence lives behind adapters.

## Invariants (hold at the end of every phase)
- Builds clean on `env:t_can485`, boots, enumerates CSCs, TX SimpBMS frames unchanged.
- No `#ifdef BOARD_*` in application logic - only in adapter files / pin_config / platformio.
- BMS brain (protocol decode, balancing, SimpBMS TX, enumeration, SDO) never forks per board.

## Adapter axes
- CAN transport: legacy-TWAI | esp_twai-v2/FD (P4) | MCP2515-SPI
- Network: native-WiFi | esp-hosted-companion (P4-Nano)
- Board: pins/power/ADC in pin_config.h + platformio env

## Bus roles (config)
- Per-bus `variant` (CSC protocol on that bus) is ORTHOGONAL to bus role: the i3 vehicle
  bus (CAN1) also carries 2 CSCs, so role cannot be inferred from variant.
- Config adds `vehicleBus` = index into buses[]. Everything vehicle-facing targets it,
  not bus 0: Victron/SimpBMS summary TX (sendBatterySummary), SDO server (node 5),
  charger-heartbeat + externalDeviceSeen detection.
- Add `CSC_VARIANT_NONE` for a vehicle-only bus (no CSCs) so it won't decode 0x100-0x1FF
  as CSC frames.
- Defaults keep T-CAN485 identical: 1 bus, vehicleBus=0.
- Lands in Phase 3 (config field); consumed by Phase 6 (SDO) + summary/charger TX. Requires
  Phase 2 bus-stamped RX (charger traffic must be attributed to the vehicle bus).

---

## Phase 1 - CAN transport abstraction (keystone, no behavior change)
Introduce a backend interface; make today's TWAI the first implementation. Single bus still.
- New `ICanBackend` { begin(cfg), sendFrame(id,data,len,ext), poll()/RX-callback, isRunning() }.
- `TwaiBackend` wraps the current `driver/twai.h` code lifted out of `CANManager.cpp`.
- `CANManager` owns a backend pointer instead of calling TWAI directly; RX task drives the
  backend's RX source and calls `processRxFrame(bus=0, msg)`.
- Files: new `src/can/ICanBackend.h`, `src/can/TwaiBackend.{h,cpp}`; edit `CANManager.{h,cpp}`.
- Accept: identical runtime behavior on t_can485; enumeration + TX frames unchanged on scope.

## Phase 2 - (bus, addr) CSC identity (still single bus, bus always 0)
Thread a bus index through the data model without adding a second bus yet.
- `I3SlaveData i3data[]` / `I3CellAcc i3acc[]` -> 2D `[MAX_BUSES][I3_MAX_MODS]`.
- `getI3SlaveData(addr)` -> `getI3SlaveData(bus, addr)`; `processRxFrame` stamps bus.
- `BMSModule` gains a bus field; `BMSModuleManager::modules[]` -> indexed by (bus,addr)
  (2D or flattened `bus*maxaddr+addr`); `getModule(addr)` -> `getModule(bus,addr)`; the
  `for x=1..BMW_I3_MAX_MODS` loops in `BMSModuleManager.cpp` become nested over buses.
- Files: `CANManager.{h,cpp}`, `BMSModule.{h,cpp}`, `BMSModuleManager.{h,cpp}`,
  `SerialConsole.cpp` (per-module prints), WiFi JSON producer.
- Accept: MAX_BUSES=1 build identical to Phase 1; all per-module output still correct.

## Phase 3 - per-bus config table (retire the global variant)
- `struct CanBusConfig { CanTransport transport; CanPins pins; uint32_t baud; uint8_t variant; }`.
- Board supplies `CanBusConfig buses[]` (in pin_config / board file). Count = table length.
- `CANManager` instantiates one backend per entry; TX generator + RX dispatch key off
  `buses[bus].variant` instead of `settings.CSCvariant`.
- Remove `settings.CSCvariant` global (keep a per-bus override path in console/NVS if wanted).
- Files: `bms_config.h`, `pin_config.h`, `CANManager.{h,cpp}`, `main.cpp` (settings init at
  290-411), `SerialConsole.cpp` (variant command -> per-bus).
- Accept: t_can485 single-entry table reproduces current behavior.
- Guard: exactly one TWAI entry allowed (classic ESP32 has one native controller).

## Phase 4 - MCP2515-over-SPI backend (first real second bus)
- `Mcp2515Backend` implementing `ICanBackend` over SPI (CS + optional INT, shared SPI).
- Bring up `env:t_2can` (or generic) with a 2-entry table: bus0=TWAI, bus1=MCP2515.
- RX servicing: TWAI task + MCP2515 serviced by INT or poll loop; frames tagged with bus.
- Files: new `src/can/Mcp2515Backend.{h,cpp}`; new platformio env; board pin_config.
- Accept: CSCs enumerate independently on both buses; module count = sum across buses.

## Phase 5 - N-bus generalization
- Variable-length table up to `MAX_BUSES` cap (static alloc); RX loop iterates all backends.
- Topology / module-count / pack aggregation already sum across buses from Phase 2-4; verify
  nothing re-introduces an addr-only assumption.
- Honest ceiling doc: min(CS pins, INT pins if interrupt-driven, SPI throughput + RX CPU),
  not CS count. RX load scales with bus count (8 CSCs/bus @ 500k).
- Accept: 3-entry synthetic config builds and services all three without addr collisions.

## Phase 6 - SDO server (node 5) - see bms-sdo-server context
- CANopen-style server: 0x605 req / 0x585 resp. Objects 0x2000 topology, 0x2002 packed
  summary (~3Hz), 0x2010 cell V, 0x2011 temps, 0x2012 balancing bitmap. Fault_flags bitfield.
- Everything sized off runtime module count (depends on Phase 2-5 dynamic sizing).
- Full contract: evj55_contexts/BMS_SDO_CONTEXT.md. Client: esp32p4_vehicle_dashboard (pi5).
- Accept: dashboard reads topology + summary + domains over one of the vehicle buses.

## Phase 7 - ESP32-P4-Nano enablement (own line item - biggest unknown)
Independent of the CAN work; do not fold into the bus refactor.
- New `env:esp32p4_nano`: riscv32 toolchain, P4 platform version, board + pin_config.
- CAN: `EspTwaiV2Backend` using the newer esp_twai node API (P4 has 2+ native controllers,
  TWAI-FD capable - verify count/API). Fits behind `ICanBackend` from Phase 1.
- Network backend abstraction: `WiFiManager` gains native-WiFi vs esp-hosted-companion
  (C5/C6) implementations. Mine esp32p4_vehicle_dashboard P4-Nano code for esp-hosted
  bring-up (reference only, not a merge).
- Accept: P4-Nano boots, serves the WiFi UI via companion, drives >=1 native CAN bus.

## Sequencing notes
- Phases 1-3 are pure refactors on existing hardware - land and validate on t_can485 before
  any new silicon. Each is independently shippable (behavior-preserving).
- Phase 4 is the first phase that needs the T-2CAN board in hand.
- Phase 6 (SDO) and Phase 7 (P4) are parallelizable once 1-5 land; 6 needs the dynamic
  sizing from 2-5, 7 needs only the backend interface from 1.
