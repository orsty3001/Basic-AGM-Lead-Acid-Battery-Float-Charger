# Firmware 2.0 for the Rev B2 mower charger

[Open the complete Arduino sketch](12v_Solar_Battery_Float_Charger/12v_Solar_Battery_Float_Charger.ino) · [Board files](../../hardware/mower-rev-b2/) · [ISP and USB wiring](../../hardware/mower-rev-b2/Build-notes.md#factory-programming-and-usb-service)

The onboard ATmega328P-AU runs at 16 MHz and 5 V. Firmware 2.0 switches ADC references for the voltage inputs and thermistor, stores validated settings in two EEPROM slots and commands D9 low during setup, calibration and detected faults. The A0 input measures the charger side of the K51 switch. A reading there cannot prove continuity to the battery or distinguish an open fuse from an open switch.

## Build and upload

1. Download the sketch in its same-named folder. Install **U8g2 2.36.19** in Arduino IDE 1.8.19. The AVR core supplies Wire and EEPROM.
2. Select **Arduino Nano → ATmega328P** and verify the sketch. With Arduino AVR Boards 1.8.3 the application uses **17,738 bytes of flash** and **886 bytes of static SRAM**. The remaining 1,162 bytes cover the stack, interrupts and runtime allocations.
3. Isolate the charging path and use current-limited bench power. A blank processor needs its bootloader and clock configuration programmed through J4 first. Disable programmer target power and use pin 2 to sense the board’s own supply. The CH340C serial connection uses a powered USB host. Leave VBUS disconnected. Follow the board’s ISP and USB wiring notes before connecting either programmer.

## Commission the board

Use a current-limited panel simulator and a battery simulator that can absorb charge current. Confirm the passive gate-off state during startup and reset. Check actual terminal voltages with a meter. A new installation starts in **SETUP** with charging disabled.

| Control | Operation |
| --- | --- |
| SW2 / D2 | Tap to change FLA or AGM. Hold for 3 seconds to disarm and enter **CAL OFF**. Tap in the menu to advance. |
| SW1 / D3 | Tap to change °C/°F. In calibration, tap for a fine adjustment or hold for 1.8 seconds for a coarse step or confirmation. |
| Both at startup | Hold both through reset and for 3 seconds after firmware starts to restore disarmed defaults. This clears saved calibration and profile edits. |

Check battery and panel gain and offset independently at two voltages each. With 12.60 V at the top of the battery divider, expect about 0.802 V at A0. With 22.00 V at the panel divider, expect about 0.954 V at A1. A0 and A1 use the nominal internal 1.1 V reference. A2 uses the 5 V supply as its reference. A 10 kΩ test resistor in place of the B3950 probe should give about half the supply and 25 °C. Verify open and short fault shutdown with the bench setup.

Confirm both charge targets against the battery manufacturer’s limits. Hold D3 on **Save & enable** with valid readings and panel voltage at least 0.70 V above battery voltage. Three healthy samples must qualify before PWM can begin. Accepted edits survive loss of power. Entering calibration disarms charging until **Save & enable** succeeds again.

The firmware inhibits charging outside **0–45 °C** at the battery case. In winter, check how much daylight coincides with an allowed battery temperature. Before moving clips, disconnect PV and verify the 5 V rail has collapsed. [Prototype acceptance checks](../../hardware/mower-rev-b2/Build-notes.md#bench-checks-for-the-25-w-variant)

## Repeat the firmware simulation

The simulator exercises the AVR application with injected sensor readings, pushbuttons, EEPROM and a responding OLED peripheral. It cannot measure the assembled power stage, K51 dropout, charge current or thermal performance.

On Linux, install a C compiler, Python 3 and the simavr development headers. Compile with the reference toolchain and keep the IDE open. From the repository root, use the unstripped ELF path in the verbose linker output.

```sh
cc -std=c11 -O2 tests/mower-rev-b2/nano_sim.c -lsimavr -o /tmp/mower-b2-sim
python3 tests/mower-rev-b2/scenarios.py /tmp/mower-b2-sim /path/to/12v_Solar_Battery_Float_Charger.ino.elf
```

The [simulator scenarios](../../tests/mower-rev-b2/scenarios.py) cover calibration, button timing, temperature and voltage faults, interrupted writes, startup, stage changes and display failures. The reference build passed 263 assertions in 36 scenarios.

Firmware and test code are licensed under [MIT](../../LICENSE). Documentation is licensed under [CC BY 4.0](../../LICENSES/CC-BY-4.0.txt).
