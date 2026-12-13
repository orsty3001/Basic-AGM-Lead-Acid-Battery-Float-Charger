# Rev B2 verification record

**December 13, 2026 · Do not fabricate.** This [EasyEDA Standard PCB](Mower-Float-Charger-Rev-B2.json) and the [review archive](Gerbers-DO-NOT-FABRICATE.zip) preserve the wire-entry layout as exported. EasyEDA 6.5.61 reported **three incomplete connections and one clearance violation**. The [earlier checks](https://github.com/orsty3001/Basic-AGM-Lead-Acid-Battery-Float-Charger/blob/148b83b32ec13fb5a9a9dcbd37f3a993ea3d83bf/hardware/mower-rev-b2/Verification.md) apply only to the previous layout.

## Where to inspect

![Four copper details showing the RX gap, separated reset pads, ground via outside the board and the ISP clearance violation](Routing-review.png)

Coordinates below are in millimeters from the top-left of the PCB bounding box, with X increasing to the right and Y down. The layer views use this same orientation.

| EasyEDA finding | Location and effect | Next layout check |
| --- | --- | --- |
| 01 · `MCU_UART_RXD_D0` open | Bottom trace `gge8801044` stops **0.197 mm** short of the copper of via `gge36944` at (36.068, 64.186). R8 pad 2 has no copper path to ATmega pin 30. | Reconnect the bottom trace to the R8 via. Check the entire path from the CH340C through R8. |
| 02 · `MCU_RESET_N` open | C41 pin 2 reaches SW3 pad 1 at (48.895, 75.171). SW3 pad 2 at (57.785, 75.171) reaches ATmega pin 29, the pull-up and ISP RESET. The bare PCB leaves those groups separate. | Restore continuity across pads 1 and 2 and verify the switch contact pairing. Auto-reset currently depends on an internal switch contact. |
| 03 · `GND` open | Via `gge8802496` at (80.899, 46.660) lies **20.899 mm beyond the right edge**. It appears on both copper layers and in the drill data. All 55 in-board ground pads and vias share one conductor, including ATmega pins **3, 5 and 21**, PV− and BAT−. | Remove the stray via or place it on its intended GND copper. Check the complete export extents, including drills. |
| 04 · ISP clearance | The bottom SCK trace `gge8800213` passes the MOSI via `gge850106` at (35.941, 51.994). EasyEDA displays 0.151 mm. The exported copper measures about **0.1445 mm**, below the configured **0.1524 mm** minimum. | Increase separation at the diagonal bend and remeasure it after export. |

**Additional profile check.** The outline has two closed mounting slots. Both copper layers also contain isolated fill inside each slot's waste area. Keep those areas clear when rebuilding the fills. Inspect the outline against both copper layers and all drills before releasing a new archive. The [component-side preview](Gerber-top-preview.png) shows only the board area, so the stray via is outside the image.

## Checks on this export

| Check | Result |
| --- | --- |
| Schematic and pin schedule | KiCad 9.0.9 reported zero ERC violations. All 177 PCB pad assignments match the pin schedule and exported schematic netlist. The 59 nets include 39 intended signal or power nets and 20 intentionally isolated pads. Matching net names alone cannot establish continuity. |
| Native PCB | 49 footprints, 9 loose pads, 133 copper track objects, 39 vias and two GND zones. The minimum drawn trace width is 0.254 mm. Native copper inspection confirms the UART and RESET pad splits and the ISP spacing issue. |
| Exported copper and plated drills | A vector check mapped all 177 pad and 39 via centers and verified plated transitions against the drill data. It found the three opens above and no shorts between assigned nets. All eight plated slots for the two fuse holders are present. |
| Independent render | A Gerbv raster check at 20 µm per pixel covered all 216 centers including the off-board via. It found the same three split nets and no shorts. |
| Mechanical outline | One exterior contour, four concave R9 reliefs and two 3.50 × 4.50 mm routed slots at 79.50 mm pitch. The finished outline remains 60.00 × 92.00 mm. Use the [fit sheet](Enclosure-fit-sheet.pdf) for an unpowered mock-up. |
| Physical release | Pending. After repairing the routing, rebuild both fills, run DRC, repeat the checks on fresh Gerbers and verify the actual enclosure, harness, fuse coordination, startup, shutdown and thermal behavior. |

## Recheck the pin assignments

From this folder, run the commands below. The Python script uses the supplied pin schedule and standard library. The optional second comparison needs KiCad installed.

```sh
python3 Electrical-check.py Mower-Float-Charger-Rev-B2.json
kicad-cli sch export netlist --format kicadxml -o /tmp/mower-b2-netlist.xml Electrical-source/Electrical-schematic.kicad_sch
python3 Electrical-check.py Mower-Float-Charger-Rev-B2.json /tmp/mower-b2-netlist.xml
```

For wiring, polarity, component values, and bench conditions, use the [build notes](Build-notes.md). Use the [mechanical fit sheet](Enclosure-fit-sheet.pdf) at actual size before drilling the box. Documentation licensed under CC BY 4.0.
