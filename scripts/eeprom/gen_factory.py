"""Generate each product's factory settings block, for a DroneCAN param erase.

An erase has to land on the page the product shipped with. Building it with
the same function as the factory image keeps factory/<PRODUCT>_eeprom_defaults.json
the only place those values live.
"""
import json
from pathlib import Path
import sys

from schema import REPO_ROOT


def generate(document, layout, firmware):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from build_factory_image import build_eeprom_page

    size = document['bufferSize']
    lines = ['/* Generated from factory/<PRODUCT>_eeprom_defaults.json. Do not edit. */', '#pragma once',
             '#include <stdint.h>']
    first = True
    for path in sorted((REPO_ROOT / 'factory').glob('*_eeprom_defaults.json')):
        defaults = json.loads(path.read_text(encoding='utf-8'))
        product = defaults['product']
        page = build_eeprom_page(defaults, firmware[0], firmware[1], layout)[:size]
        lines.append(f'#{"if" if first else "elif"} defined({product})')
        lines.append('#define HAVE_FACTORY_SETTINGS 1')
        lines.append(f'static const uint8_t factory_settings[{size}] = {{')
        for start in range(0, size, 12):
            lines.append('    ' + ', '.join(f'0x{x:02x}' for x in page[start:start + 12]) + ',')
        lines.append('};')
        first = False
    if not first:
        lines.append('#endif')
    return '\n'.join(lines + [''])
