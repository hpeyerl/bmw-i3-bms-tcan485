# Dual-CAN design: BMS bus + vehicle bus (and >8 modules)

Status: **design / not yet implemented**. Target board: **LilyGo T-2CAN**
(native ESP32 TWAI + a second SPI CAN controller — MCP2515 or MCP2518FD).
Current board is the T-CAN485 (one TWAI + RS-485); this is a board swap, not a
custom HAT.

## Motivation — one change, two wins

1. **Offload the CSC firehose from the vehicle bus.** In BMWI3BUS mode the i3
   CSCs broadcast on `0x080–0x1FF`. On the vehicle's shared 500 kbit/s bus this
   measured **~68% of ~74% total load** (~2700 frames/s). Moving it to a
   dedicated BMS bus drops the vehicle bus to **~6%**, leaving room for Zombie,
   dashboard, ISA shunt, M5Dial, and future devices.
2. **Run >8 modules.** A second CAN interface gives a second CSC address space,
   so modules whose CSC addresses collide can be segregated.

## Current topology (single bus)

Everything shares one wire: CSC traffic (`0x080–0x1FF`), BMS summary (`0x35x`),
Zombie (`0x510–0x513`), M5Dial (`0x300/0x301`), ISA shunt (`0x52x`). The BMS
reads the CSCs and TXes the pack summary onto the same bus the vehicle uses.

## Key protocol facts

- BMWI3BUS frame ID = `type` (bits [8:4]) + `module address` (bits [3:0]).
  The address is a **4-bit nibble → up to 16 modules addressable on one bus.**
  (`CANManager.cpp`: `mod_addr = id & 0x0F`.)
- CSC frames are `0x100–0x1FF`; vehicle frames are `0x300+`. **No ID overlap**,
  so a low-rate CSC segment and the vehicle bus *can* share one physical wire.
- `BMS_MAX_MODULES = 16` already, so the module model needs no structural change
  for 10 — just `numSeries` and the pack-sum math.

## The three-networks / two-controllers tension

There are three logical networks — **CSC-A** (main modules), **CSC-B** (the
colliding/extra modules), and the **vehicle bus** — but only two controllers.
One bus must carry two networks. Two viable topologies:

### Option A — re-address CSCs to unique nibbles (preferred, if it works)
Because the address nibble supports 0–15, re-enumerate all modules to unique
addresses (the firmware already has assign-ID: `0x0A0`, serial `E`/`A`/`Z`).
Then:

| Bus | Carries |
|-----|---------|
| CAN1 (native TWAI) | **all** CSC modules (one BMS bus) |
| CAN2 (MCP2515/FD)  | **vehicle bus only** |

Clean "BMS CAN vs vehicle CAN" split, no doubling up. **Blocked on:** whether
the i3 CSCs accept a reassigned address or are effectively fixed.

### Option B — segregate colliding modules on CAN2 (fallback)
If the CSCs can't be re-addressed:

| Bus | Carries |
|-----|---------|
| CAN1 (native TWAI) | CSC segment A — 8 modules (the ~68% firehose) |
| CAN2 (MCP2515/FD)  | CSC segment B — extra modules **+** vehicle bus |

Segment B (`0x1xx`, a couple modules, light) and the vehicle bus (`0x3xx+`)
coexist without collision. RX disambiguates identical CSC IDs **by source bus**:
`CAN1 addr N → module N`, `CAN2 addr N → module 8+N`.

**Throughput:** keep the ~68% firehose on the **native TWAI** (hardware FIFO);
the SPI MCP2515 comfortably handles the light CAN2 load. If the board's second
controller is an MCP2518FD, there's even more headroom.

## Firmware changes (either option)

- Abstract `CANManager` to **two interfaces**: existing TWAI + an SPI
  MCP2515/2518FD driver (library TBD once the exact chip is confirmed).
- Per-bus RX; in Option B apply the source-bus → module-offset mapping.
- Bump `numSeries`; sum pack voltage / SoC across all modules.
- BMS summary TX (`0x35x`) and charger/inverter heartbeat RX → the **vehicle**
  bus (CAN2 in A, CAN2 in B).
- CSC wake/enum/balance-reset commands → the relevant CSC bus(es).
- Settings: per-bus role + module-to-bus assignment.

## Suggested phasing

1. **Dual-interface plumbing + move vehicle traffic to CAN2** (all CSCs stay on
   CAN1, still 8 modules). Banks the 74%→6% win and de-risks the second-
   controller driver. Now flash-and-test wirelessly via the new OTA path.
2. **Add >8-module support** — Option A (re-address) or Option B (segment B on
   CAN2).

## Open questions

- Second controller on the T-2CAN: **MCP2515 vs MCP2518FD** (picks the driver).
- **Re-addressing viability** of the i3 CSCs (decides Option A vs B).
- Exact target module topology / final `numSeries`.

## Related

- OTA (espota/HTTP) is now in place, so both phases can be flashed wirelessly
  after the initial USB install — see `platformio.ini` `[env:t_can485_ota]`.
- CSC temp decode was corrected separately (read cell NTCs `0x17N` D1–D4, not the
  CSC IC temp in D5).
