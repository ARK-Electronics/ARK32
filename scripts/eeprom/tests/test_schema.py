"""Language/compatibility tests: histories, rejected edits and exact factory IO."""
import copy
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

SCRIPTS = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(SCRIPTS / 'eeprom'))
sys.path.insert(0, str(SCRIPTS))
from schema import (REPO_ROOT, default_bytes, from_raw, load_schema, resolve_field,
                    resolve_schema, to_raw, validate_json_schema, validate_layout)
from build_factory_image import FactoryImageError, bootloader_version, build_eeprom_page, encode_advance_degrees, encode_motor_kv


class SchemaTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.document = load_schema()

    def test_firmware_tuple_and_enum_history(self):
        old = resolve_schema(self.document, 3, '2.16')['fields']
        new = resolve_schema(self.document, 3, '32.0')['fields']
        self.assertEqual(old['motorPoles']['raw']['max'], 64)
        self.assertEqual(new['motorPoles']['raw'], {'min': 2, 'max': 128})
        self.assertEqual([v['raw'] for v in old['variablePwmFreq']['values']], [0, 1])
        self.assertEqual([v['raw'] for v in new['variablePwmFreq']['values']], [0, 1, 2])
        self.assertIn('canNode', old)
        self.assertNotIn('maxRampSpeed', resolve_schema(self.document, 2, '2.16')['fields'])
        self.assertIsNone(resolve_field({'minFirmwareVersion': '32.1'}, 3, '32.0'))
        self.assertIsNotNone(resolve_field({'minFirmwareVersion': '2.9'}, 3, '2.10'))

    def test_overlay_order_and_one_level_merge(self):
        f = {'raw': {'min': 0, 'max': 1}, 'ui': {'widget': 'slider'}, 'versions': {
            'firmware:32.0+': {'raw': {'max': 128}, 'values': [{'raw': 2, 'name': 'latest'}]},
            'eeprom:3+': {'raw': {'max': 100}},
            'firmware:2.18+': {'raw': {'max': 64}},
            'default': {'ui': {'disabledWhen': {'field': 'x', 'op': 'eq', 'raw': 0}}}}}
        r = resolve_field(f, 3, '32.0')
        self.assertEqual(r['raw'], {'min': 0, 'max': 128})
        self.assertEqual(r['ui']['widget'], 'slider')
        self.assertIn('disabledWhen', r['ui'])
        self.assertEqual(r['values'], [{'raw': 2, 'name': 'latest'}])

    def test_unknown_overlay_keys_do_not_change_field_identity(self):
        field = {'alias': ['ORIGINAL'], 'default': {'raw': 1}, 'versions': {
            'default': {'alias': ['CHANGED'], 'default': {'raw': 2}, 'unknown': True}}}
        resolved = resolve_field(field)
        self.assertEqual(resolved['alias'], ['ORIGINAL'])
        self.assertEqual(resolved['default'], {'raw': 1})
        self.assertNotIn('unknown', resolved)

    def test_disjoint_storage_reinterpretation(self):
        doc = copy.deepcopy(self.document)
        old = copy.deepcopy(doc['fields']['reserved0'])
        old['maxFirmwareVersion'] = '31.255'
        doc['fields']['legacyReserved'] = old
        doc['fields']['reserved0']['minFirmwareVersion'] = '32.0'
        validate_layout(doc)
        doc['fields']['legacyReserved']['maxFirmwareVersion'] = '32.0'
        with self.assertRaisesRegex(ValueError, 'overlaps'):
            validate_layout(doc)

    def test_disjoint_layout_reinterpretation(self):
        doc = copy.deepcopy(self.document)
        old = copy.deepcopy(doc['fields']['reserved0'])
        old['maxEepromVersion'] = 2
        doc['fields']['legacyReserved'] = old
        doc['fields']['reserved0']['minEepromVersion'] = 3
        validate_layout(doc)

    def test_gap_overlap_alias_and_group_rejected(self):
        cases = [('gap', lambda d: d['fields'].pop('reserved0')),
                 ('overlap', lambda d: d['fields']['motorPoles'].update(offset=26)),
                 ('alias', lambda d: d['fields']['motorPoles'].update(alias=['MOTOR_KV'])),
                 ('group', lambda d: d['groups']['can'].update(minEepromVersion=4)),
                 ('membership', lambda d: d['groups']['motor']['fields'].append('currentLimit')),
                 ('width', lambda d: d['fields']['motorPoles'].update(size=2))]
        for name, mutate in cases:
            with self.subTest(name=name):
                doc = copy.deepcopy(self.document)
                mutate(doc)
                with self.assertRaises(ValueError):
                    validate_layout(doc)

    def test_invalid_language_storage_overlay_and_predicate_rejected(self):
        for mutate in [lambda d: d.update(version='2.0.0'),
                       lambda d: d['fields']['motorPoles']['versions']['firmware:32.0+'].update(offset=22),
                       lambda d: d['fields']['motorPoles'].update(cName='motor_poles'),
                       lambda d: d['fields']['motorPoles'].update(ui={'visibleWhen': {'all': []}})]:
            doc = copy.deepcopy(self.document)
            mutate(doc)
            with self.assertRaises(ValueError):
                validate_json_schema(doc)

    def test_unknown_same_major_metadata_is_accepted(self):
        doc = copy.deepcopy(self.document)
        doc['fields']['motorKv']['futureConsumer'] = {'help': 'ignored'}
        validate_json_schema(doc)
        validate_layout(doc)

    def test_default_blob_and_erased_tail(self):
        golden = bytes.fromhex((REPO_ROOT / 'schema/eeprom-defaults.hex').read_text())
        self.assertEqual(default_bytes(self.document), golden)
        self.assertEqual(len(golden), 48)
        self.assertEqual(golden[3:5], bytes([1, 35]))
        self.assertEqual(golden[43:45], bytes([141, 102]))

    def test_defaults_match_upstream_default_page(self):
        # Upstream AM32 2.22 default_settings[] (Src/DroneCAN/DroneCAN.c at
        # am32-firmware/AM32 22c85490). Upstream layout 4 uses bytes 13-14
        # (brake_on_zero_throttle 0-9, demag_comp 0-4); before this they held
        # the legacy name characters "05", which an upstream tool reads as
        # out-of-range values. Byte 1 differs only because upstream's literal
        # still says 3 and its boot stamps 4.
        upstream = bytes.fromhex('0103010123a004000a64003202000031200000000101011a'
                                 '1864370e0000050080808032003200000f0a0a8d66060100')
        ours = default_bytes(self.document, 4)
        self.assertEqual(len(ours), len(upstream))
        self.assertEqual([i for i in range(len(ours)) if ours[i] != upstream[i]], [1])
        fields = resolve_schema(self.document, 4)['fields']
        self.assertEqual((fields['brakeOnZeroThrottle']['offset'], fields['demagComp']['offset']), (13, 14))
        product = json.loads((REPO_ROOT / 'factory/ARK_4IN1_F051_eeprom_defaults.json').read_text())
        page = build_eeprom_page(product, 32, 0, 4)
        self.assertLessEqual(page[13], 9)
        self.assertLessEqual(page[14], 4)

    def test_exact_factory_conversion_rejects_quantization(self):
        self.assertEqual(encode_motor_kv(1020), 25)
        self.assertEqual(encode_advance_degrees(15), 26)
        with self.assertRaisesRegex(FactoryImageError, 'not representable exactly'):
            encode_motor_kv(1000)
        with self.assertRaisesRegex(FactoryImageError, 'not representable exactly'):
            encode_advance_degrees(16)
        field = resolve_schema(self.document)['fields']['motorKv']
        self.assertEqual(to_raw(field, 1000), 25)
        self.assertEqual(from_raw(field, 25), 1020)

    def test_factory_page_keeps_historical_bytes(self):
        product = json.loads((REPO_ROOT / 'factory/ARK_4IN1_F051_eeprom_defaults.json').read_text())
        page = build_eeprom_page(product, 32, 0, 3)
        import hashlib
        # Captured from the pre-schema production encoder and product JSON
        # (0ddd802a...), then byte 5 max_ramp 20 -> 10 for the exact ramp,
        # then bytes 13-14 "05" -> 0 (upstream brake_on_zero_throttle and
        # demag_comp; see test_defaults_match_upstream_default_page),
        # then byte 46 input_type 1 -> 0 (Auto, so PWM arms out of the box).
        self.assertEqual(hashlib.sha256(page).hexdigest(), '6118a0c00cf9c71c67cde34f618f8cfe148d15f293438d360e0b910ffd5a74c1')
        self.assertEqual(page[46], 0)
        self.assertEqual(page[48:], b'\xff' * (1024 - 48))
        # The shipped page is layout 4: identical except the version byte.
        page4 = build_eeprom_page(product, 32, 0, 4)
        self.assertEqual(page4[1], 4)
        self.assertEqual(page4[:1] + page4[2:], page[:1] + page[2:])

    def test_factory_page_carries_the_shipped_bootloader_version(self):
        # The bootloader rewrites byte 2 to its own version on the first
        # software reset unless the page already holds it.
        product = json.loads((REPO_ROOT / 'factory/ARK_4IN1_F051_eeprom_defaults.json').read_text())
        plain = build_eeprom_page(product, 32, 3, 4)
        stamped = build_eeprom_page(product, 32, 3, 4, bootloader_ver=18)
        self.assertEqual(stamped[2], 18)
        self.assertEqual(stamped[:2] + stamped[3:], plain[:2] + plain[3:])

    def test_bootloader_version_of_the_committed_bootloaders(self):
        f051 = REPO_ROOT / 'Bootloaders/AM32_F051_BOOTLOADER_ARK4IN1_V18.bin'
        g431 = REPO_ROOT / 'Bootloaders/AM32_G431_BOOTLOADER_ARKG4_CAN_V20.bin'
        self.assertEqual(bootloader_version(f051.read_bytes(), f051), 18)
        self.assertEqual(bootloader_version(g431.read_bytes(), g431), 20)
        with self.assertRaisesRegex(FactoryImageError, 'file name says V19'):
            bootloader_version(g431.read_bytes(), Path('AM32_G431_BOOTLOADER_ARKG4_CAN_V19.bin'))
        with self.assertRaisesRegex(FactoryImageError, 'cannot tell'):
            bootloader_version(f051.read_bytes(), Path('bootloader.bin'))

    def test_can_erase_restores_the_factory_page(self):
        import re
        import gen_factory
        header = gen_factory.generate(self.document, 4, (32, 0))
        block = header[header.index('defined(ARK_G431_CAN)'):].split('};')[0]
        erased = bytes(int(x, 16) for x in re.findall(r'0x([0-9a-f]{2})', block))
        product = json.loads((REPO_ROOT / 'factory/ARK_G431_CAN_eeprom_defaults.json').read_text())
        self.assertEqual(erased, build_eeprom_page(product, 32, 0, 4)[:self.document['bufferSize']])
        fields = resolve_schema(self.document, 4, (32, 0))['fields']
        shown = {key: from_raw(fields[key], erased[fields[key]['offset']])
                 for key in ('motorKv', 'servoLowThreshold', 'servoHighThreshold', 'servoNeutral')}
        # The configurator skeleton's 2220 kV and 1006/2006/1502 us are what an
        # erase used to leave on a shipped 12S CAN ESC.
        self.assertEqual(shown, {'motorKv': 1020, 'servoLowThreshold': 1020,
                                 'servoHighThreshold': 1980, 'servoNeutral': 1500})

    def test_factory_temperature_accepts_disabled_sentinels_and_endpoints(self):
        product = json.loads((REPO_ROOT / 'factory/ARK_4IN1_F051_eeprom_defaults.json').read_text())
        for temperature in (255, 141, 70, 140):
            with self.subTest(temperature=temperature):
                product['settings']['temperature_limit'] = temperature
                page = build_eeprom_page(product, 32, 0, 3)
                self.assertEqual(page[43], temperature)
                self.assertEqual(page[44], 102)

    def test_factory_temperature_rejects_invalid_and_inexact_values(self):
        product = json.loads((REPO_ROOT / 'factory/ARK_4IN1_F051_eeprom_defaults.json').read_text())
        for temperature in (69, 142, 254, 256, 70.5, 139.5):
            with self.subTest(temperature=temperature):
                product['settings']['temperature_limit'] = temperature
                with self.assertRaises(FactoryImageError):
                    build_eeprom_page(product, 32, 0, 3)

    def test_factory_current_preserves_sentinels_and_display_conversion(self):
        product = json.loads((REPO_ROOT / 'factory/ARK_4IN1_F051_eeprom_defaults.json').read_text())
        for current, expected_raw in ((0, 0), (102, 102), (100, 50), (200, 100)):
            with self.subTest(current=current):
                product['settings']['current_limit'] = current
                page = build_eeprom_page(product, 32, 0, 3)
                self.assertEqual(page[44], expected_raw)
        for current in (1, 201, 204, 255):
            with self.subTest(current=current):
                product['settings']['current_limit'] = current
                with self.assertRaises(FactoryImageError):
                    build_eeprom_page(product, 32, 0, 3)

    def test_generation_is_deterministic(self):
        with tempfile.TemporaryDirectory() as directory:
            cmd = [sys.executable, str(SCRIPTS / 'eeprom/eeprom_tool.py'), 'generate', '--out', directory]
            subprocess.run(cmd, check=True)
            before = {p.name: p.read_bytes() for p in Path(directory).iterdir()}
            subprocess.run(cmd, check=True)
            self.assertEqual(before, {p.name: p.read_bytes() for p in Path(directory).iterdir()})

    def test_parallel_generation(self):
        with tempfile.TemporaryDirectory() as directory:
            cmd = [sys.executable, str(SCRIPTS / 'eeprom/eeprom_tool.py'), 'generate', '--out', directory]
            processes = [subprocess.Popen(cmd) for _ in range(3)]
            self.assertEqual([p.wait() for p in processes], [0, 0, 0])
            self.assertEqual(len(list(Path(directory).iterdir())), 5)

    def test_frozen_gui_schema_assets(self):
        import shutil
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory) / 'eeprom-schema'
            for relative in ['schema/eeprom.json', 'schema/eeprom.schema.json', 'Inc/version.h']:
                destination = base / relative
                destination.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(REPO_ROOT / relative, destination)
            script = (f'import sys; sys.path.insert(0, {str(SCRIPTS / "eeprom")!r}); '
                      f'sys.frozen=True; sys._MEIPASS={directory!r}; '
                      'import schema; assert schema.load_schema()["bufferSize"] == 192')
            subprocess.run([sys.executable, '-c', script], check=True)


if __name__ == '__main__':
    unittest.main()
