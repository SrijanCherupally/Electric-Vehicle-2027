# EV Controller v1.3

Fab-only revision of [v1.2](../controller-v1.2/README.md): same schematic, parts, placement and routing. It changes only the vias, so JLCPCB no longer requires its paid 4-Wire Kelvin test.

Schematic PDF, netlists, STEP model and render: see [`controller-v1.2/`](../controller-v1.2). They have not changed.

## What changed since v1.2

| Area | Change | Why |
|---|---|---|
| Vias | Every via (209) is now **0.25 mm hole / 0.45 mm pad**. v1.2 mixed seven sizes, including 42 vias at 0.2/0.4 mm. | JLCPCB requires the paid 4-Wire Kelvin test for 0.2/0.4 mm vias. One size also keeps the drill file to a single tool. |
| Via rule | EasyEDA via default and minimum set to 0.25/0.45 mm | New vias come out the same size |
| Clearance | 22 short signal segments next to the interleaved via combs (DRVx_AVDD combs, M1/M2 IN lines, M2 encoder, QSPI, IMU_INT1, M1_ENC_A) narrowed from 0.2 mm to 0.13-0.16 mm | Keep 0.1 mm track-to-via clearance with the larger via pads. All carry only mA. |

The VBAT, VBUS and GND stitching vias went from 0.5-0.6 mm down to 0.45 mm. VBAT still has 15 vias in parallel.

Compared with the v1.2 fab files, the pick-and-place also shows C14 and C22 (driver 1 µF caps) about 0.5 mm further left (-X). That edit was made in EasyEDA after the v1.2 export, not as part of the via change. DRC passes with them in the new position.

## Files

| Folder | Contents |
|---|---|
| `fabrication/` | JLCPCB upload set: Gerber + drill zip, BOM, pick-and-place (CPL) |
| `project/` | EasyEDA Pro project (`.epro`), open with File > Import |

The BOM has the same parts and quantities as v1.2. Only the column order differs: it was exported from EasyEDA 4.1 inside JLCONE.

## Ordering (JLCPCB)

1. Upload `fabrication/*_Gerber.zip`, 4 layers, 1.6 mm, 1 oz.
2. Enable PCBA (Economic works: every part is Economic-compatible), top side.
3. Upload the BOM and CPL from `fabrication/`.

## Status

EasyEDA DRC: 0 violations, 81/81 nets routed. Via drill file: one tool, 0.25 mm x 209.
