# Multi-bus / Portable BMS - Build Plan

Goal: one firmware, one repo, runs on LilyGo T-CAN485 (1 CAN), T-2CAN (2 CAN), generic
ESP32 + SPI-CAN (N CAN), and ESP32-P4-Nano. BMS logic stays MCU-agnostic; all platform
divergence lives behind adapters.

PRIMARY DRIVER: support packs LARGER than one stock BMW i3 (8 CSC / 96S) - target up to
**120S** (10 x 12S modules).

KEY CONSTRAINT (CSC addressing): a CSC's CAN frames carry its module address in the ID
(native i3 = dedicated IDs 0x3D1+n; polled variants = ID low nibble). Two CSCs with the SAME
address transmit the SAME IDs -> a hard CAN collision. You can only put N modules on ONE bus
if all N have UNIQUE addresses. Combining two stock packs (each fixed at addresses 1-8) gives
DUPLICATE addresses -> they CANNOT share a bus. BMWI3BUS CSCs cannot be re-addressed by this
firmware (the assign-ID flow is native-i3 only), so for Herb's packs the duplicates are real.

Therefore 120S path = SPLIT ACROSS BUSES, one pack per bus (the T-2CAN's 2 buses), using the
(bus,addr) identity: bus0 pack A (addr 1-8), bus1 pack B (addr 1-2) -> (0,1)..(0,8),(1,1),(1,2).
Single-bus >8 is ONLY possible with genuinely unique addresses (e.g. re-addressed spare CSCs
to 9,10), which is not available for BMWI3BUS here. The polled-variant ID space does have room
for 16 addresses (low nibble) - that is necessary but NOT sufficient; unique addressing is the
real gate. Raising the software cap (I3_MAX_MODS guard + TX poll-slot loop) is still needed so
a bus can hold >8 uniquely-addressed modules, but it does not solve duplicate addresses.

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

## Phase 8 - BMW Hybrid CSC variant (CAN, rides the existing variant axis)
Another BMW CSC family that speaks its own CAN protocol. NOT a new axis - it is just a new
`CSC_VARIANT_BMWHYBRID` plus a decode path in processRxFrame (and a TX command if the
protocol needs polling), exactly like BMWI3BUS. Selectable per bus via `CANx_VARIANT=n`.
- Lift: reverse-engineer / confirm the Hybrid CAN frame layout, then add the variant.
- No change to identity, config, or storage - the per-bus variant model already covers it.
- Accept: a Hybrid pack enumerates and reports cell V / temps on its bus.

## Phase 9 - Heterogeneous module transports: ModuleSource abstraction (Tesla serial)
Support mixing Tesla modules (serial/UART, ~612500 baud to Tesla BMBs) with the CAN CSCs in
one pack. This is a NEW axis ABOVE ICanBackend - a transport at the acquisition layer, not a
CAN protocol - so it does NOT fit the (bus, addr) / variant model.
- Introduce a `ModuleSource` interface: `poll()` populates the shared BMSModule pool for the
  slots it owns. `CanModuleSource` wraps today's CANManager/backends; `TeslaSerialModuleSource`
  is the re-ported UART path.
- BMSModuleManager already aggregates transport-agnostically; needs a source/slot-allocation
  model since the global index g=bus*8+addr is CAN-specific.
- Lift: (1) RE-PORT the Tesla UART acquisition (exists upstream TeslaBMS/SimpBMS: BMSUtil,
  UART read/request-response framing - was removed from this fork, never validated here);
  (2) a hardware serial link (isolated UART @ 612500 - check if the board's RS-485 transceiver
  suits it or a separate level-shifter/isolator is needed).
- Data model is ALREADY ready: BMSModule has variable numCells (Tesla ~6s, BMW 12s) + 2 temps,
  so a mixed pack represents fine once both sources feed it.
- Accept: a pack with both Tesla and BMW modules reports one unified pack summary.

## Phase 10 - Contactor weld-detect -> CAN broadcast
Sense the HV contactor weld-detect lines routed into the CAN box and broadcast their state
on the vehicle bus for the evj55 dashboard to display. Already sketched in
evj55_contexts/CAN_architecture.md ("FUTURE IDEA").
- Hardware: the front-box weld-detect sense pins (InDtsch12 pin 8 HV+Welded / pin 9 HV-Welded)
  are ~12V when active vs the 3.3V GPIO -> each needs conditioning: an OPTOCOUPLER (isolation,
  preferred) or a resistor divider + clamp. Two channels into two spare GPIOs.
- board_config: add the 2 weld-sense GPIOs per board (compile-time, like the CAN pins).
- Firmware: debounce-read the 2 inputs; publish a weld/contactor-status frame (new manufacturer
  CAN ID) periodically + on change, on vehicleBus. Keep it a plain broadcast, not SDO.
- Dashboard (evj55): decode + display the stuck-contactor / weld status.
- Accept: asserting a weld-sense input shows up on the dashboard within one broadcast period.

## Phase 11 - BMW PHEV variant + module-geometry generalization (the >8-module / 120S enabler)
BMW PHEV (SP06/SP41/SP44) CSCs are CAN, 0x080-polled - SAME family as Mini-E/BMWI3BUS, so the
protocol drops in as another CSC_VARIANT_BMWPHEV (decode branch + 50ms TX poll) with NO loop/
dispatch restructuring; its cell encoding is identical to Mini-E (lo+(hi&0x3F)*256 mV, 6
sub-frames, framesRx==0x3F). Reference: ~/GitHub/M5Dial-BMS (src/bms_config.h + CANManager).
The real work is GEOMETRY - PHEV breaks the hardcoded i3 dimensions, and this is also what
unlocks 120S:
- i3 = 12 cells / 2 temps / 8 modules-per-bus; PHEV = 16 cells / 4 temps / up to 12/bus (SP44
  is 8 cells x 12 modules). 120S = 10x12S i3 modules.
- Generalize the fixed dims: size per-module arrays to the max (BMSModule cellVolt[16],
  temperatures[4]; I3SlaveData cellV[16]/temp[4]); make cells_per_module / temps_per_module
  VARIABLE (per variant/module) instead of the BMW_I3_CELLS_PER_MOD(12)/hardcoded-2 constants
  used in BMSModuleManager loops, SdoServer topology, and the decode.
- Raise the per-bus module cap above 8 for the polled variants (BMW_I3_MAX_MODS / I3_MAX_MODS /
  MODULE_GINDEX stride / MAX_MODULES_TOTAL). Native-i3 static-ID variant stays 8/bus.
- SDO contract already supports this: 0x2000 has cells_per_module/temps_per_module fields - BMS
  side just stops hardcoding 12/2. Caveat: a MIXED-geometry pack (PHEV 16S + i3 12S together)
  strains those single topology fields; decide if that's ever wanted.
- Mixing: PHEV cells 0x120-0x17F overlap Mini-E/BMWI3BUS -> same-bus mixing still out; one
  variant per bus (different buses fine).
- Accept: a 120S pack (10 i3-style modules, single-bus with raised cap and/or split across the
  T-2CAN's 2 buses) enumerates and reports correctly; a PHEV pack reports 16 cells / 4 temps.

## Sequencing notes
- Phases 1-3 are pure refactors on existing hardware - land and validate on t_can485 before
  any new silicon. Each is independently shippable (behavior-preserving).
- Phase 4 is the first phase that needs the T-2CAN board in hand.
- Phase 6 (SDO) and Phase 7 (P4) are parallelizable once 1-5 land; 6 needs the dynamic
  sizing from 2-5, 7 needs only the backend interface from 1.
- Phase 8 (BMW Hybrid) is small and independent - just a new CAN variant, do it whenever the
  protocol is decoded. Phase 9 (Tesla serial) is the heaviest and most independent: a new
  acquisition axis gated on re-porting the UART code + a hardware serial path.
