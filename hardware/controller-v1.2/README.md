# EV Controller v1.2

Controller board for the 2027 Science Olympiad Div C Electric Vehicle, designed in EasyEDA Pro. Same board outline, MCU and drivers as [v1](../controller-v1/README.md), revised for gimbal motors and easier FOC debugging.

![Board render](pcb/board_render.png)

## What changed since v1

| Area | Change | Why |
|---|---|---|
| Motor driver supply | 100 nF 50 V cap (C45, C46) right at VM pins 7-9 of each DRV8317H, tied straight to PGND pin 10 | The switching current needs a cap right at the FETs. v1 only had 100 nF at pin 20 |
| Current sense | DRV8317H GAIN pin floating: **1 V/A** (+-1.65 A) instead of 0.25 V/A | 4x finer current readings for ~1 A gimbal motors. Firmware: `CSA_GAIN_V_PER_A 1.0f` |
| Surge | SMF13A TVS (D5) across VBAT | Clamps regen and hot-plug spikes |
| Grounding | GND copper patches with multiple vias on the bulk and VM caps and the TVS; extra vias on the buck caps; GND traces removed where the plane already connects | Low-impedance returns for high-current caps |
| Routing | DRVx_AVDD rerouted identically on both drivers; stray micro-segments removed | Clean, matching layout |
| Probing | Labeled 1.3 mm test pads on the back (below) | Scope the phase currents without guessing |

## Test pads (back side)

All pads are 1.3 mm, PCB-only (not assembled), labeled on the back silkscreen.

**Motor 1 line**, along the left edge as seen from the top (it is on the right when you flip the board), top to bottom: `3V3`, `GND`, `M1 IA`, `M1 IC`, `GND`, `VBAT`. A `1V/A 1.65V=0A` note sits above the line.

**Motor 2**, next to its driver: `M2 IC` with a `GND` pad beside it.

Current-sense outputs read 1.65 V at 0 A, 1 V/A. Phase B has no pad (its trace is in the middle of a 0.4 mm bundle); on a scope IB = -(IA + IC), and the firmware's `scopedump` logs all three phases. The FOC sync signal is on J10 pin 3 (EXP IO).

## Overview

| | |
|---|---|
| MCU | RP2350B (QFN-80) + W25Q128JV 16 MB QSPI flash, 12 MHz crystal |
| Motor drivers | 2x DRV8317H, 3x PWM mode, 3 current-sense amps each (1 V/A) |
| IMU | ICM-42688-P on SPI0 |
| Power | XT30 battery input (8x AA NiMH), TPS54202 buck to 3.3 V, USB-C VBUS/VBAT Schottky OR-ing, SMF13A TVS |
| Motor outputs | 2x MR30 (3-phase BLDC) |
| I/O | 5x SH1.0 5-pin ports (2 motor encoders, 2 odometry encoders, UART/expansion), START + RESET + BOOT buttons, status LED |
| Board | 4-layer, 38 x 39.4 mm body + 4 corner tabs with M3 holes (GND), 1 oz copper |

Stackup: L1 signals + VBAT/GND pours, L2 solid GND plane, L3 VBAT / +3V3 split, L4 signals + GND pour.

## Files

| Folder | Contents |
|---|---|
| `fabrication/` | JLCPCB upload set: Gerber + drill zip, BOM, pick-and-place (CPL) |
| `schematic/` | Schematic PDF, schematic BOM, netlist |
| `pcb/` | STEP 3D model, PCB netlist, render |
| `project/` | EasyEDA Pro project (`.epro`), open with File > Import |

## Ordering (JLCPCB)

1. Upload `fabrication/*_Gerber.zip`, 4 layers, 1.6 mm, 1 oz.
2. Enable PCBA (Economic works: every part is Economic-compatible), top side.
3. Upload the BOM and CPL from `fabrication/`.

All 33 parts were in stock for a 2-board order on 2026-11-29. Lowest stock: MR30PB-M (373, need 4 for 2 boards).

## Status

EasyEDA DRC: 0 violations, 81/81 nets routed. Bottom silkscreen checked readable from the back in the exported Gerber.
