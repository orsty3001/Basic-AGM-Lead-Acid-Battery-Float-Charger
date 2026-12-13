# Mower solar maintainer · Rev B2

Rev B2 fits the controller, USB bridge and 5 V regulator on a 60 × 92 mm board for a parked mower. It uses a 25 W nominal 12 V solar panel and a 12 V flooded lead-acid or AGM battery. The board carries an ATmega328P-AU, CH340C and LM2576-5.0. The Arduino Nano selection in the IDE sets the build target for the onboard processor.

**December 13, 2026 · Wire-entry layout · Do not fabricate or power.** EasyEDA reports three incomplete connections and one spacing violation. The exported copper confirms the opens. See the [four findings and mounting-slot check](Verification.md) before using the files.

The 5 A solar fuse holder now sits at 45° in the upper-right corner to leave room for incoming wires. Both pairs of power leads line up horizontally. The board outline, mounting slots, circuit and firmware are unchanged. Compare the [previous layout](https://github.com/orsty3001/Basic-AGM-Lead-Acid-Battery-Float-Charger/tree/148b83b32ec13fb5a9a9dcbd37f3a993ea3d83bf/hardware/mower-rev-b2) if you need the earlier routing.

## Cable entry

View the component side with F1 at the top. **The pairs have opposite polarity order.** Dimensions are in millimeters from the top-left corner of the board's bounding box, rightward and downward. These are solder-pad centers. Lay out the gland holes on the actual enclosure with the cables and strain relief in place.

| Cable | Left pad (X, Y) | Right pad (X, Y) | Drill |
| --- | --- | --- | --- |
| Panel | PV− (25.15, 12.56) | PV+ (35.05, 12.56) | 2.80 mm |
| Battery | BAT+ (26.29, 79.11) | BAT− (35.31, 79.11) | 2.80 mm |

## Build files

| Task | Files |
| --- | --- |
| Inspect the board | [EasyEDA Standard PCB source](Mower-Float-Charger-Rev-B2.json) · [Gerber preview](Gerber-top-preview.png) |
| Check the circuit | [Schematic PDF](Electrical-schematic.pdf) · [Editable KiCad 9 project and symbols](Electrical-source/) · [Pin schedule](Electrical-pins.csv) |
| Check the box | [Full-size enclosure fit sheet](Enclosure-fit-sheet.pdf) |
| Assemble and wire | [Parts list](Prototype-parts.md) · [Wiring, gate drive, fuses and bench checks](Build-notes.md) |
| Program and calibrate | [Firmware 2.0 and setup instructions](../../src/mower-rev-b2/) |
| Review routing failures | [Verification record](Verification.md) · [Pin checker](Electrical-check.py) · [As-exported Gerbers and plated drills, do not fabricate](Gerbers-DO-NOT-FABRICATE.zip) |

Download the PCB JSON using GitHub’s **Download raw file** control. In EasyEDA Standard, choose **File → Open → EasyEDA**. Download the complete KiCad source directory together so its local symbol library resolves. The schematic and PCB are maintained in separate editors. Repeat the pin comparison in the verification record after changing either design.

## Before ordering a prototype

Resolve all [open routing and profile findings](Verification.md), rebuild the fills and repeat the checks on a fresh export. Physical fit, fault protection and thermal behavior also need validation. The 10 A battery fuse can pass more energy than K51 can withstand.

1. Print the fit sheet at 100% and measure both 50 mm bars. Check the slots against the actual posts, then check the lid, cable glands, display, buttons and fuse access. K51 sits only 0.94 mm from the lower-left corner relief and about 0.59 mm from C31.
2. Check the SL-506P contact pairs and physical dimensions. Use separate 5 A solar and 10 A battery blades and a suitably rated inline fuse close to the battery post. The grounded heatsink needs an insulated mounting kit for the live IRF4905 tab.
3. Confirm the panel’s cold open-circuit voltage, short-circuit current and battery-specific charging limits. The 25 W design still needs current-limited bench tests before any unattended use. The firmware inhibits charging outside 0–45 °C at the battery probe.

The component-side preview shows the board area. The isolated GND via beyond the right edge is outside this view.

![Rev B2 top copper, silkscreen, outline and plated drills](Gerber-top-preview.png)

Design by StJohn Lennox-Kerr (K4IOK). Hardware is licensed under [CERN-OHL-P-2.0](../../LICENSES/CERN-OHL-P-2.0.txt), documentation under [CC BY 4.0](../../LICENSES/CC-BY-4.0.txt), and firmware and verification code under [MIT](../../LICENSE).
