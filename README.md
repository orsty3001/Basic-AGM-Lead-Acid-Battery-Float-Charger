# Arduino 12 V solar battery maintainer

This project uses PWM to maintain a flooded lead-acid or AGM battery from a nominal 12 V, 25 W solar panel. Choose the board by its hardware before downloading a sketch or fabrication file.

| Board | Identify it by | Files |
| --- | --- | --- |
| **Mower Rev B2** | 60 × 92 mm enclosure PCB with a soldered ATmega328P-AU, CH340C and LM2576-5.0 | [PCB, schematic and fit sheet](hardware/mower-rev-b2/) · [Firmware 2.0 and calibration](src/mower-rev-b2/) |
| **Original Nano charger** | Plug-in Arduino Nano and separate buck converter | [Original sketch](src/12v_Solar_Battery_Float_Charger.ino) · [Manual](docs/User%20Manual.md) · [Rev C Gerbers](Gerber/) |

## Mower Rev B2 · December 13, 2026

**All four routing errors are resolved.** EasyEDA checked 59 of 59 nets and reported zero errors. Independent checks of the exported Gerbers found no opens or shorts. See the [corrected board](hardware/mower-rev-b2/) and [routing details](hardware/mower-rev-b2/Verification.md).

The rotated solar fuse leaves room for the enclosure wiring. The [full-size fit sheet](hardware/mower-rev-b2/Enclosure-fit-sheet.pdf) shows the wire positions. Rev B2 remains a prototype pending fabrication review, enclosure fit and bench testing. Firmware 2.0 is unchanged and inhibits charging below 0 °C (32 °F) at the battery probe.

[<img src="hardware/mower-rev-b2/Gerber-top-preview.png" width="300" alt="Rev B2 component side with F1 angled at the upper right and the cable pads at each end">](hardware/mower-rev-b2/)

## Original Arduino Nano charger

This project is an open-source Arduino-based smart solar maintainer designed to keep a 12V automotive battery (Lead Acid or AGM) fully charged using a small solar panel (25W recommended).
It is ideal for vehicles stored long-term without access to AC power—such as an SUV parked under a future carport or in remote locations.

The system performs full three-stage charging (Bulk → Absorb → Float) with temperature compensation and includes a built-in OLED status display, calibration tools, and support for both °C and °F temperature units.

Features

Smart 3-Stage Charging: Bulk, Absorption, and Float—just like commercial maintainers.
PWM-Based Charge Control: Simple, efficient, and reliable for 12 V nominal panels.
Battery Type Selection: Choose between FLA and AGM, each with its respective voltage target.
Temperature Compensation: Adjusts charge voltage based on battery temp (NTC sensor).
OLED Display (SSD1306): Real-time readout of:
Battery voltage
Solar panel voltage
Battery temperature (°C/°F option)
Charge stage
PWM output level
State of charge estimate

Dual-Button Menu System:

Button 1: Mode & menu navigation
Button 2: Adjust/confirm settings

On-Device Calibration:

ADC scaling & offset
Capture bulk & float voltages
Select °C / °F
All settings saved to EEPROM
Night mode turns off PWM when panel voltage drops. Verify reverse current on the assembled board.

Hardware Overview

The charger uses simple, robust components:
Arduino Nano (ATmega328P)
25 W nominal 12 V solar panel. A 100 W panel requires separate current, thermal and protection checks.
P-channel MOSFET for high-side PWM control
Schottky blocking diode (5 A+)
NTC 10k thermistor for temperature sensing
SSD1306 OLED display
Two momentary pushbuttons
Voltage divider resistors for battery & panel sensing
Fuse and wiring (automotive rated)
A full BOM is included in the project.

Why PWM Instead of MPPT?

For maintaining a healthy car battery with a 25 W panel, PWM is:
Simpler
More reliable outdoors
Nearly as efficient for this use case
Much easier to implement without a custom buck converter
The design focuses on long-term reliability, low idle power, and easy DIY assembly.

How It Works

At sunrise, the panel voltage rises and the Arduino boots.
Battery voltage and temperature are read via analog inputs.
Depending on the battery level and profile (FLA/AGM), the charger enters:

Bulk: Maximum safe current (PWM full/variable)

Absorb: Hold target voltage for a timed period

Float: Maintain ~13.5–13.6 V to prevent self-discharge

If the panel voltage drops (clouds or night), the charger switches to NIGHT mode and disconnects.
EEPROM stores calibration, battery type, and °C/°F preference.

Intended Use

Long-term storage of cars, trucks, SUVs, boats, tractors, generators, etc.
Situations where AC power isn’t available (driveways, fields, carports).
Prevents sulfation and preserves battery life.
This project was designed to maintain a car battery for a vehicle being parked under a carport in an area that doesn't have power ran to it. 

## Licensing

- Firmware and verification code use the [MIT License](LICENSE).
- Hardware, schematics and BOM use [CERN-OHL-P-2.0](LICENSES/CERN-OHL-P-2.0.txt).
- Documentation uses [CC BY 4.0](LICENSES/CC-BY-4.0.txt).

## Contributing

Pull requests are welcome—especially improvements to:

Charge algorithms
Temperature modeling
Display UX

Hardware design (relay version, MOSFET upgrades, MPPT experiments)
