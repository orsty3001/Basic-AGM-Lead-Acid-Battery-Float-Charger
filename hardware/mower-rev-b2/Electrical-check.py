#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Check all EasyEDA footprint and loose-pad nets against the B2 electrical schedule.

Usage: python3 Electrical-check.py Mower-Float-Charger-Rev-B2.json
To also compare KiCad's own schematic netlist, first export it with
  kicad-cli sch export netlist --format kicadxml -o schematic.xml Electrical-source/Electrical-schematic.kicad_sch
then pass schematic.xml as the second argument. The checks cover pin/net assignments,
including each NC landing, but do not measure copper spacing or continuity.
"""
import argparse
import csv
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('board', type=Path)
    parser.add_argument('xml', type=Path, nargs='?')
    args = parser.parse_args()
    with Path(__file__).with_name('Electrical-pins.csv').open(newline='') as f:
        table = list(csv.DictReader(f))
    board = json.loads(args.board.read_text())
    actual = {}
    errors = []
    for line in board['shape']:
        group = line.split('#@$')
        owner = group[0].split('~')
        for shape in group:
            t = shape.split('~')
            if t[0] == 'PAD':
                key = (owner[6] if owner[0] == 'LIB' else t[12], t[8])
                if key in actual:
                    errors.append(f'duplicate PCB pad {key}')
                actual[key] = t[7]
    wanted = {(r['pcb_object'],r['pcb_pad']):r['pcb_net'] for r in table}
    if len(wanted) != len(table):
        errors.append('duplicate PCB pad in schedule')
    for key in sorted(actual.keys() | wanted.keys()):
        if actual.get(key) != wanted.get(key):
            errors.append(f'PCB {key}: expected {wanted.get(key)}; found {actual.get(key)}')
    if args.xml:
        doc = ET.parse(args.xml)
        nets = {}
        for n in doc.findall('nets/net'):
            name = n.get('name').lstrip('/')
            members = n.findall('node')
            for pin in members:
                key = (pin.get('ref'), pin.get('pin'))
                if key in nets:
                    errors.append(f'duplicate schematic pin {key}')
                nets[key] = 'NC' if len(members) == 1 and name.startswith('unconnected-(') else name
        expected = {(r['reference'],r['schematic_pin']):r['schematic_net'] for r in table}
        for key in sorted(nets.keys() | expected.keys()):
            if nets.get(key) != expected.get(key):
                errors.append(f'schematic {key}: expected {expected.get(key)}; found {nets.get(key)}')
    if errors:
        print('\n'.join(errors), file=sys.stderr)
        return 1
    ncs = sum(row['schematic_net'] == 'NC' for row in table)
    active = {row['schematic_net'] for row in table if row['schematic_net'] != 'NC'}
    print(f'{len(table)} pin assignments, {len(active)} connected nets, {ncs} individually unrouted pads matched.')
    if args.xml:
        print('PCB and KiCad-exported schematic both match the electrical schedule.')
    return 0

if __name__ == '__main__':
    raise SystemExit(main())
