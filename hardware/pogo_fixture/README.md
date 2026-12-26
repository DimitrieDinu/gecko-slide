# 5-Point Pogo Pin Fixture

A support-free 3D-printed fixture for an unmodified 0.65 mm SES-imagotag V300 (`EDG3-0590A`) PCB. The board slides into two side slots, and five pogo pins in the lid press down on the factory test points on the **2 BOT** side.

## Files

| File | Description |
|---|---|
| `pogo_case_body.stl` | Body: slotted side rails with entry funnel, end stop, and recessed bottom support holes. About 49 × 42 × 23 mm. |
| `pogo_case_lid.stl` | Lid, 6 mm thick. Holds the pogo pins, has engraved signal labels (`VCC`, `GND`, `RST`, `CLK`, `DIO`, `ANT`), and prevents 180° reverse assembly via an asymmetric screw corner. |
| `pogo_case.scad` | OpenSCAD source for both parts. |

## Hardware

| Part | Qty | Notes |
|---|---|---|
| P75 pogo pins | 5 | 1.02 mm barrel. Use **P75-B1** (spear), **P75-E2** (cone), or **P75-H** (crown) tips for bare factory test pads/vias. |
| M3×12 screws | 4 | Attach the lid. |
| M3×16 nylon screws | 3 | Optional board supports (fit flush in bottom counterbores; trim M3×20 if used). |

## Pin Mapping

All five signals and the antenna end (`ANT`) are engraved on the top face of the lid:

| Pin | Label | Signal | Notes |
|---|---|---|---|
| P1 | `VCC` | Tag power | Do **not** drive 3.3 V here while CR2450 batteries are installed (remove cells first, or use as `VTref` sense only). |
| P2 | `GND` | Ground | Ground reference. |
| P3 | `RST` | `nRESET` | Hardware reset line. |
| P4 | `CLK` | `SWCLK` | `PA1`. |
| P5 | `DIO` | `SWDIO` | `PA2`. |

## Holes

| Location | Qty | Purpose |
|---|---|---|
| Lid, 1.22 mm | 5 | Pogo pins (ream gently with a 1.05–1.1 mm drill bit if tight after printing). |
| Lid, 3.4 mm, near corners | 4 | Clearance for lid screws (asymmetric corner keys orientation). |
| Top of side rails, 2.6 mm | 4 | Lid screws thread in here. |
| Floor, 2.6 mm + 6.4 mm counterbore | 3 | Support screws inserted from below into verified component-free zones on **1 TOP**. |

## Exporting STL Files

In OpenSCAD, set `part = "body";` (or `"lid"`), press **F6** (Render), then **File → Export → Export as STL...**, or run:

```bash
openscad -D 'part="body"' -o pogo_case_body.stl pogo_case.scad
openscad -D 'part="lid"'  -o pogo_case_lid.stl  pogo_case.scad
```

## Assembly

1. Print `pogo_case_lid.stl` first and lay it directly over your **2 BOT** test points to verify all 5 holes align visually before printing the body.
2. Glue the P75 pogo pins into the lid with the **barrel rim flush** with the underside of the lid (the spring plunger protrudes ~4.3 mm, giving ~1.3 mm of travel against the 3.0 mm lid-to-board gap; ~6 mm of barrel sticks out the top for soldering probe wires).
3. Print `pogo_case_body.stl` flat on the bed (no supports needed with `FEET = 0`).
4. If using support screws, thread the 3 nylon M3×16 screws in from below so they do not yet stick up above the floor.
5. Slide the board in, antenna end first, until it hits the end stop. The side marked **2 BOT** faces **up**; components and battery contacts (**1 TOP**) face **down**.
6. Bolt on the lid (it only fits in one orientation, with `ANT` toward the antenna end).
7. Turn the 3 support screws up until they lightly touch the flat PCB underside.

## Before You Print

- Measure the center-to-center distance between P1 (`VCC`) and P3 (`RST`). The model assumes **32.74 mm**. If yours differs, set `CAL = measured / 32.74` in `pogo_case.scad` and re-export both STL files.

## Status

The models render in OpenSCAD and support coordinates were verified against photos of both sides of the PCB, but the fixture has not yet been printed or tested on a board. Pin positions carry an estimated photo error of about ±0.5 mm.
