# SPDX-License-Identifier: MIT
"""Exercise the linked charger ELF against emulated ADC, I2C, buttons and EEPROM."""

from pathlib import Path
import binascii
import argparse
import struct
import subprocess
import sys


def config(agm=0, fahrenheit=0, enabled=1, pv_offset=0):
    return struct.pack(
        "<8hBBB",
        1000,
        0,
        1000,
        pv_offset,
        14400,
        13500,
        14600,
        13600,
        agm,
        fahrenheit,
        enabled,
    )


def record(seq, config, version=1):
    b = struct.pack("<BH", version, seq) + config
    return b"\xa7" + b + struct.pack("<H", binascii.crc_hqx(b, 0xFFFF))


def eeprom(addr, data):
    return [f"eput {addr+i} {value}" for i, value in enumerate(data)]


def adc(bat, pv, ntc):
    return f"adc {round(bat*1000*6.8/106.8)} {round(pv*1000*6.8/156.8)} {ntc}"


def tap(b, count=1):
    return [
        x
        for _ in range(count)
        for x in [
            f"buttons {int(b==2)} {int(b==3)}",
            "run 130",
            "buttons 0 0",
            "run 130",
        ]
    ]


def hold(b, ms=3800):
    return [f"buttons {int(b==2)} {int(b==3)}", f"run {ms}", "buttons 0 0", "run 250"]


base = eeprom(64, record(1, config()))
valid = adc(12.1, 22.0, 2500)
cases = {}

cases["blank"] = [
    valid,
    "start-off",
    "run 2800",
    "expect-off",
    "assert cfg 18 1 0",
    "assert fault 0 1 0",
    "status",
]

for magic, unitoff in [(0x42, 42), (0x43, 50)]:
    cases[f"legacy{magic}"] = [
        "eput 0 " + str(magic),
        "eput 1 1",
        f"eput {unitoff} 1",
        valid,
        "run 800",
        "expect-off",
        "assert cfg 16 1 1",
        "assert cfg 17 1 1",
        "assert cfg 18 1 0",
        "assert cfg 0 2 1000",
        "assert cfg 4 2 1000",
    ]

cases["sequence_wrap"] = (
    eeprom(64, record(65535, config(0, 0)))
    + eeprom(96, record(0, config(1, 1)))
    + [
        valid,
        "run 900",
        "assert cfg 16 1 1",
        "assert cfg 17 1 1",
        "assert cfg 18 1 1",
        "status",
    ]
)
cases["validcrc_badvalue"] = eeprom(64, record(5, config(enabled=7))) + [
    valid,
    "run 1600",
    "expect-off",
    "assert cfg 18 1 0",
]
cases["bad_version"] = eeprom(64, record(5, config(), version=2)) + [
    valid,
    "run 1600",
    "expect-off",
    "assert cfg 18 1 0",
]
v = bytearray(record(5, config()))
v[15] ^= 4
cases["bad_crc_all"] = eeprom(64, v) + [
    valid,
    "run 1600",
    "expect-off",
    "assert cfg 18 1 0",
]

cases["sensor_limits"] = base + [
    valid,
    "start-off",
    "run 1050",
    "expect-off",
    "run 1350",
    "assert cfg 18 1 1",
    "assert stage 0 1 1",
    "assert fault 0 1 0",
    "peek duty 0 1",
    "peek ntcRaw 0 2",
    "status",
]
for b, p, n, f in [
    (12.1, 22, 5000, 4),
    (12.1, 22, 0, 5),
    (12.1, 22, 4200, 6),
    (12.1, 22, 1300, 6),
    (0, 22, 2500, 1),
    (15.3, 22, 2500, 2),
    (12.1, 26, 2500, 3),
]:
    cases["sensor_limits"] += [
        adc(b, p, n),
        "run 650",
        f"assert fault 0 1 {f}",
        "expect-duty 0 0",
        "start-off",
        "run 580",
        "expect-off",
        valid,
        "run 2200",
        "assert fault 0 1 0",
        "assert stage 0 1 1",
    ]
cases["sensor_limits"] += [
    adc(12.1, 0, 2500),
    "run 650",
    "assert stage 0 1 0",
    "expect-duty 0 0",
    "start-off",
    "run 580",
    "expect-off",
    "status",
]

cases["absorb"] = base + [
    valid,
    "run 2600",
    "assert stage 0 1 1",
    adc(14.4, 22, 2500),
    "run 2200",
    "assert stage 0 1 2",
    adc(13.9, 22, 2500),
    "run 900",
    "assert previousInBand 0 1 0",
    "write absorbQualified 0 4 2699750",
    "run 1250",
    "assert stage 0 1 2",
    "assert absorbQualified 0 4 2699750",
    adc(14.4, 22, 2500),
    "run 1400",
    "assert stage 0 1 3",
    "assert duty 0 1 0",
    "status",
]
cases["wall_cap"] = base + [
    valid,
    "run 2600",
    adc(14.4, 22, 2500),
    "run 1600",
    "assert stage 0 1 2",
    adc(13.9, 22, 2500),
    "run 650",
    "write absorbWall 0 4 -5400000",
    "run 650",
    "assert stage 0 1 3",
    "status",
]
cases["taps"] = (
    base
    + [
        valid,
        "run 2600",
        "assert cfg 16 1 0",
        "buttons 1 0",
        "run 4",
        "buttons 0 0",
        "run 6",
        "buttons 1 0",
        "run 4",
        "buttons 0 0",
        "run 200",
        "assert cfg 16 1 0",
    ]
    + tap(2)
    + ["assert cfg 16 1 1"]
    + tap(3)
    + [
        "assert cfg 17 1 1",
        "reset",
        "run 1200",
        "assert cfg 16 1 1",
        "assert cfg 17 1 1",
        "assert cfg 18 1 1",
        "status",
    ]
)
cases["calibration"] = (
    base
    + [valid, "run 2500"]
    + hold(2)
    + ["assert inMenu 0 1 1", "expect-duty 0 0", "start-off"]
    + hold(3, 3200)
    + ["assert cfg 0 2 1010", "assert cfg 4 2 1000"]
    + tap(2, 4)
    + hold(3, 3200)
    + ["assert cfg 0 2 1010", "assert cfg 4 2 1010", "expect-off", "status"]
)
cases["factory_reset"] = eeprom(64, record(9, config(1, 1))) + [
    valid,
    "buttons 1 1",
    "run 6000",
    "expect-off",
    "assert cfg 18 1 0",
    "assert cfg 16 1 0",
    "assert cfg 17 1 0",
    "buttons 0 0",
    "run 1500",
    "expect-off",
    "reset",
    "run 1800",
    "expect-off",
    "assert cfg 18 1 0",
]
cases["oled_absent"] = base + [
    "oled 0",
    valid,
    "run 2300",
    "expect-off",
    "assert fault 0 1 8",
]
# Test every conventional completed-byte boundary of this alternating-slot save
# under a reboot. The new commit byte is written last in the real sketch.
src = record(23, config(1, 0))
dst = record(24, config(1, 1))
cases["torn_slot"] = [valid] + eeprom(64, src)
for cut in range(len(dst) + 1):
    image = bytearray([0xFF] * len(dst))
    image[0] = 0
    image[1 : 1 + min(cut, len(dst) - 1)] = dst[1 : 1 + min(cut, len(dst) - 1)]
    if cut == len(dst):
        image[0] = dst[0]
    cases["torn_slot"] += eeprom(96, image) + [
        "reset",
        "run 650",
        "assert cfg 16 1 1",
        f"assert cfg 17 1 {int(cut==len(dst))}",
    ]
cases["temp_bounds"] = base + [
    valid,
    "run 2600",
    adc(12.1, 22, 3745),
    "run 700",
    "assert fault 0 1 0",
    "peek tempC 0 4",
    "peek absorbMv 0 2",
    "peek floatMv 0 2",
    "status",
]
cases["persist_and_enable"] = (
    base
    + [valid, "run 2500"]
    + hold(2)
    + tap(2, 4)
    + hold(3, 2300)
    + [
        "assert cfg 4 2 1010",
        "reset",
        "run 2000",
        "expect-off",
        "assert cfg 4 2 1010",
        "assert cfg 18 1 0",
    ]
    + hold(2)
    + tap(2, 11)
    + [adc(12.1, 5, 2500), "run 800"]
    + hold(3, 2300)
    + ["assert inMenu 0 1 1", "assert cfg 18 1 0", valid, "run 750"]
    + hold(3, 2300)
    + [
        "assert inMenu 0 1 0",
        "assert cfg 18 1 1",
        "reset",
        "run 2300",
        "assert cfg 4 2 1010",
        "assert stage 0 1 1",
        "status",
    ]
)
cases["rollover"] = base + [
    valid,
    "run 2200",
    "write timer0_millis 0 4 -1300",
    "run 250",
    "buttons 1 0",
    "run 3700",
    "assert inMenu 0 1 1",
    "buttons 0 0",
    "run 220",
    "assert cfg 16 1 0",
    "assert cfg 18 1 0",
    "assert item 0 1 0",
    "expect-duty 0 0",
    "status",
]
cases["live_oled_loss"] = base + [
    valid,
    "run 2400",
    "assert stage 0 1 1",
    "oled 0",
    "run 900",
    "assert fault 0 1 8",
    "expect-duty 0 0",
    "start-off",
    "run 800",
    "expect-off",
    "oled 1",
    "run 950",
    "expect-off",
]
cases["release_early"] = eeprom(64, record(9, config(1, 1))) + [
    valid,
    "buttons 1 1",
    "run 800",
    "expect-off",
    "buttons 0 0",
    "run 1000",
    "assert cfg 18 1 1",
    "assert cfg 16 1 1",
    "assert cfg 17 1 1",
]
for magic, addr, unit in [(0x42, 10, 42), (0x43, 18, 50)]:
    prof = struct.pack("<8f", 14.1, 2700, 13.4, -0.018, 14.7, 3600, 13.55, -0.024)
    cases[f"migrate_profile_{magic}"] = (
        ["eput 0 " + str(magic), "eput 1 1", f"eput {unit} 1"]
        + eeprom(addr, prof)
        + [
            valid,
            "run 1200",
            "assert cfg 8 2 14100",
            "assert cfg 10 2 13400",
            "assert cfg 12 2 14700",
            "assert cfg 14 2 13550",
            "assert cfg 18 1 0",
            "expect-off",
        ]
    )
cases["refs"] = base + [
    valid,
    "run 2300",
    "refs 0 8",
    "refs 1 8",
    "refs 2 2",
    "range batMv 0 2 12060 12140",
    "range pvMv 0 2 21950 22050",
    "range ntcRaw 0 2 510 513",
    "range absorbMv 0 2 14398 14402",
    "range floatMv 0 2 13498 13502",
    "status",
]
cases["load_trip"] = base + [
    valid,
    "run 2400",
    "loaded 975",
    "run 450",
    "assert fault 0 1 2",
    "expect-duty 0 0",
    "range loadedMv 0 2 15100 15500",
    "range batMv 0 2 12060 12140",
    "status",
]
cases["rebulk_float"] = base + [
    adc(12.7, 22, 2500),
    "run 2400",
    "assert stage 0 1 3",
    valid,
    "run 3600",
    "assert stage 0 1 3",
    "run 2200",
    "assert stage 0 1 1",
]
cases["cap_targets"] = eeprom(64, record(3, config(1, 0))) + [
    adc(12.1, 22, 3835),
    "run 2400",
    "assert fault 0 1 0",
    "assert absorbMv 0 2 14800",
    "assert floatMv 0 2 13800",
    adc(12.1, 22, 1680),
    "run 1100",
    "assert fault 0 1 0",
    "range absorbMv 0 2 14000 14500",
    "range floatMv 0 2 13100 13500",
    "status",
]
cases["fast_taps"] = base + [valid, "run 2200"] + hold(2)
for index in range(1, 25):
    cases["fast_taps"] += [
        "buttons 1 0",
        "run 80",
        "buttons 0 0",
        "run 80",
        f"assert item 0 1 {index%12}",
    ]
cases["fast_taps"] += [
    "buttons 0 1",
    "run 5",
    "buttons 0 0",
    "run 5",
    "buttons 0 1",
    "run 75",
    "buttons 0 0",
    "run 5",
    "buttons 0 1",
    "run 5",
    "buttons 0 0",
    "run 80",
    "assert cfg 0 2 1002",
    "expect-duty 0 0",
]
cases["peak_trip"] = base + [
    valid,
    "run 2400",
    "spike 975",
    "run 450",
    "assert fault 0 1 2",
    "expect-duty 0 0",
    "range peakMv 0 2 15100 15500",
    "range loadedMv 0 2 12100 12275",
    "status",
]
cases["peak_rail"] = base + [
    valid,
    "run 2400",
    "spike 1200",
    "run 450",
    "assert fault 0 1 2",
    "expect-duty 0 0",
    "assert loadedPeakRaw 0 2 1023",
    "range loadedMv 0 2 12100 12400",
    "status",
]
permit = ["eput 60 90"]
for name in (
    "sequence_wrap",
    "sensor_limits",
    "absorb",
    "wall_cap",
    "taps",
    "calibration",
    "factory_reset",
    "oled_absent",
    "torn_slot",
    "temp_bounds",
    "persist_and_enable",
    "rollover",
    "live_oled_loss",
    "release_early",
    "refs",
    "load_trip",
    "rebulk_float",
    "cap_targets",
    "fast_taps",
    "peak_trip",
    "peak_rail",
):
    cases[name] = permit + cases[name]
cases["one_bad_slot"] = (
    permit
    + base
    + eeprom(96, v)
    + [
        valid,
        "run 2200",
        "assert cfg 18 1 0",
        "assert sequence 0 2 2",
        "expect-off",
        "reset",
        "run 2200",
        "assert cfg 18 1 0",
        "expect-off",
    ]
)
for v_permit in [0, 1, 91, 255]:
    cases["permit_" + str(v_permit)] = base + [
        f"eput 60 {v_permit}",
        valid,
        "run 2000",
        "assert cfg 18 1 0",
        "expect-off",
    ]
cases["torn_revoke"] = (
    permit
    + base
    + [valid, "run 2200", "assert stage 0 1 1", "eput 60 0"]
    + eeprom(96, b"\x00" + record(2, config(enabled=0))[1:13])
    + ["reset", "run 2200", "assert cfg 18 1 0", "expect-off"]
)
cases["torn_rearm"] = (
    eeprom(64, record(3, config(enabled=0)))
    + eeprom(96, record(4, config(enabled=1)))
    + [
        "eput 60 0",
        valid,
        "run 2000",
        "assert sequence 0 2 4",
        "assert cfg 18 1 0",
        "expect-off",
        "eput 60 90",
        "reset",
        "run 2200",
        "assert cfg 18 1 1",
        "assert stage 0 1 1",
    ]
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("simulator", type=Path, help="compiled nano_sim executable")
    parser.add_argument("elf", type=Path, help="Arduino build .ino.elf with symbols")
    parser.add_argument(
        "scenario", nargs="*", help="optional scenario names; default is all"
    )
    args = parser.parse_args()
    selected = args.scenario or list(cases)
    unknown = [name for name in selected if name not in cases]
    if unknown:
        parser.error("unknown scenario: " + ", ".join(unknown))
    total = 0
    passed = 0
    for name in selected:
        result = subprocess.run(
            [args.simulator.resolve(), args.elf.resolve()],
            input="\n".join(cases[name]) + "\n",
            text=True,
            capture_output=True,
        )
        checks = sum(line.startswith("PASS ") for line in result.stdout.splitlines())
        total += checks
        if result.returncode:
            print(result.stdout, result.stderr, file=sys.stderr)
        else:
            passed += 1
        print(f"{name}: {checks} checks passed, exit {result.returncode}", flush=True)
    print(f"{total} passing assertions; {passed}/{len(selected)} scenarios passed.")
    return int(passed != len(selected))


if __name__ == "__main__":
    sys.exit(main())
