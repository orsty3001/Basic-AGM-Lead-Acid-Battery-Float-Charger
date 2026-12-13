# Rev B2 verification record

**December 13, 2026 · Corrected wire-entry layout.** EasyEDA Standard 6.5.61 reported **59 / 59 nets and zero DRC errors**. Two independent checks of the [exported Gerbers and drills](Gerbers-for-review.zip) found no opens or shorts between assigned nets. The [PCB source](Mower-Float-Charger-Rev-B2.json) and review archive come from the same saved board.

## Routing corrections

![Updated copper showing the UART connection, reset bridge, removed ground via and increased separation between the ISP nets](Routing-review.png)

| Previous finding | Result on the corrected PCB |
| --- | --- |
| UART receive | Bottom trace `gge8801044` now reaches via `gge36944`. R8 pad 2 and ATmega pin 30 share a continuous copper path. |
| Reset switch | Top trace `gge8802548` joins SW3 pads 1 and 2. C41, ATmega pin 29, the pull-up and ISP RESET connect on the bare PCB. |
| Ground | The off-board via `gge8802496` and its drill are gone. All 55 ground pads and vias form one connected group, including ATmega pins **3, 5 and 21**, PV− and BAT−. |
| ISP spacing | The SCK track and MOSI via previously separated by 0.1445 mm now have about 1.244 mm of clearance. The closest bottom-layer copper anywhere between the two nets is **0.3048 mm**. |

The [previous export](https://github.com/orsty3001/Basic-AGM-Lead-Acid-Battery-Float-Charger/blob/8b22212e70c211a16accdaea187c666be93e45e4/hardware/mower-rev-b2/Verification.md) used a 0.1524 mm clearance and 0.254 mm minimum track width. The saved rules now specify approximately 0.100 mm and 0.209 mm respectively. The actual routing also clears the earlier limits. The tightest measured spacing between different assigned nets is about **0.168 mm** between BUCK_5V and ISP_MISO_D12 on the top layer. The narrowest drawn track remains **0.254 mm**.

## Export checks

| Check | Result |
| --- | --- |
| Schematic and pin schedule | KiCad 9.0.9 reported zero ERC violations. All 177 PCB pad assignments match the pin schedule and exported schematic netlist. There are 39 signal or power nets and 20 intentionally isolated pads. |
| Native PCB | 49 footprints, 9 loose pads, 134 copper track objects, 38 vias and two GND zones. No split pad groups or different-net clearance violations were found. |
| Gerber geometry and drills | All 177 pads and 38 vias mapped to their expected copper groups. Each plated transition has drill data. All eight fuse-holder slots are present. No drills lie outside the board. |
| Independent Gerbv render | At 20 µm per pixel, all 215 pad and via centers mapped to the expected 59 nets, with zero opens and zero shorts. |
| Board outline | One exterior contour with four concave R9 reliefs and two 3.50 × 4.50 mm slots at 79.50 mm center spacing. The finished outline remains 60.00 × 92.00 mm. |

## Fabrication review

The following details remain in the unmodified EasyEDA export. Confirm them with the board manufacturer before ordering.

- **Ground fill.** A small isolated top-layer fill island lies about 0.077 mm from the adjacent ground pour near (36.32, 55.45) mm, measured right and down from the top-left of the board's bounding box. This same-net gap predates the routing fixes. Check the fabricator's minimum etch gap or remove the floating island on the next pour.
- **Mounting slots.** Both copper layers contain isolated fill inside the material to be removed for the two slots. Verify that both internal contours are processed as unplated routed cutouts and that the finished slots are clear.

The board remains a prototype. The enclosure fit, cable clearance, startup and shutdown behavior, fault protection and temperature rise still require physical checks. See the [full-size fit sheet](Enclosure-fit-sheet.pdf) and [bench procedure](Build-notes.md#bench-checks-for-the-25-w-variant).

## Recheck the pin assignments

From this folder, run the commands below. The Python script uses the supplied pin schedule and standard library. The optional second comparison needs KiCad installed.

```sh
python3 Electrical-check.py Mower-Float-Charger-Rev-B2.json
kicad-cli sch export netlist --format kicadxml -o /tmp/mower-b2-netlist.xml Electrical-source/Electrical-schematic.kicad_sch
python3 Electrical-check.py Mower-Float-Charger-Rev-B2.json /tmp/mower-b2-netlist.xml
```

For wiring, polarity, component values, and bench conditions, use the [build notes](Build-notes.md). Use the [mechanical fit sheet](Enclosure-fit-sheet.pdf) at actual size before drilling the box. Documentation licensed under CC BY 4.0.
