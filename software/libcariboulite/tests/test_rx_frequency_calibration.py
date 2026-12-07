#!/usr/bin/env python3
"""Cross-language EEPROM format and SDK correction tests; no hardware required."""
import ctypes as C
import math
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest

import test_rx_calibration_eeprom as fixtures

ee = fixtures.ee
SRC = Path(__file__).parents[1] / 'src'


class Calibration(C.Structure):
    _fields_ = [('valid', C.c_bool), ('min_hz', C.c_uint64), ('max_hz', C.c_uint64),
                ('offset_hz', C.c_double), ('error_ppm', C.c_double)]


class Calibrations(C.Structure):
    _fields_ = [('rx', Calibration), ('tx', Calibration)]


class SDKTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.directory = tempfile.TemporaryDirectory()
        cls.libs = []
        for name, flags in [('strict', []), ('production', ['-ffast-math', '-fno-math-errno', '-funroll-loops'])]:
            binary = Path(cls.directory.name) / (name + '.so')
            subprocess.run(['cc', '-D_GNU_SOURCE', '-shared', '-fPIC', '-std=c11', '-O3', '-Wall', '-Wextra', '-Werror',
                            *flags, str(SRC / 'rx_frequency_calibration.c'), '-o', str(binary)], check=True)
            lib = C.CDLL(str(binary))
            lib.frequency_calibrations_parse.argtypes = [C.c_void_p, C.c_size_t, C.c_char_p, C.POINTER(Calibrations)]
            lib.frequency_calibration_command.argtypes = [C.POINTER(Calibration), C.c_double,
                                                            C.c_uint32, C.c_uint32, C.POINTER(C.c_double)]
            lib.frequency_calibration_command.restype = C.c_bool
            lib.frequency_calibration_actual.argtypes = [C.POINTER(Calibration), C.c_double]
            lib.frequency_calibration_actual.restype = C.c_double
            cls.libs.append(lib)

    @classmethod
    def tearDownClass(cls):
        cls.directory.cleanup()

    def setUp(self):
        self.fixture = fixtures.CalibrationTests()
        self.fixture.setUp()
        self.image = ee.prepare(self.fixture.image, self.fixture.source)

    def parse(self, lib, image, board=None, direction='rx'):
        cal = Calibrations(Calibration(True, 1, 2, 3, 4), Calibration(True, 1, 2, 3, 4))
        status = lib.frequency_calibrations_parse(image, len(image),
                str(board or self.fixture.board).encode(), C.byref(cal))
        return status, getattr(cal, direction)

    def test_python_image_and_inverse_model(self):
        for lib in self.libs:
            status, cal = self.parse(lib, self.image)
            self.assertEqual(status, 1)
            self.assertEqual(cal.offset_hz, self.fixture.source['actual_tuner_model']['offset_hz'])
            for target in [160700000., 482100000., 803500000., 1124900000.]:
                command = C.c_double()
                self.assertTrue(lib.frequency_calibration_command(C.byref(cal), target,
                                2495000000, 32000000, C.byref(command)))
                self.assertGreater(command.value, target)
                self.assertAlmostEqual(lib.frequency_calibration_actual(C.byref(cal), command.value), target, places=5)
                # Quantization belongs in the nominal domain before applying the forward model.
                actual = lib.frequency_calibration_actual(C.byref(cal), command.value + 2)
                self.assertAlmostEqual(actual-target, 2*(1+cal.error_ppm*1e-6), places=5)

    def test_scope_and_nonfinite_target(self):
        for lib in self.libs:
            _, cal = self.parse(lib, self.image)
            for target, intermediate, reference in [
                    (100000000., 2495000000, 32000000),
                    (1200000000., 2495000000, 32000000),
                    (482100000., 2480000000, 32000000),
                    (482100000., 2495000000, 26000000),
                    (float('nan'), 2495000000, 32000000),
                    (float('inf'), 2495000000, 32000000)]:
                command = C.c_double()
                self.assertFalse(lib.frequency_calibration_command(C.byref(cal), target,
                                 intermediate, reference, C.byref(command)))
                self.assertTrue(math.isnan(command.value) if math.isnan(target) else command.value == target)

    def test_tx_record_coexists_with_rx_and_uses_its_own_bounds(self):
        tx_only = ee.prepare(self.fixture.image, self.fixture.tx_source)
        both = ee.prepare(self.image, self.fixture.tx_source)
        for lib in self.libs:
            self.assertFalse(self.parse(lib, self.image, direction='tx')[1].valid)
            self.assertFalse(self.parse(lib, tx_only)[1].valid)
            self.assertEqual(self.parse(lib, both)[1].offset_hz, self.fixture.source['actual_tuner_model']['offset_hz'])
            status, tx = self.parse(lib, both, direction='tx')
            self.assertEqual(status, 1)
            self.assertTrue(tx.valid)
            command = C.c_double()
            for target in [30100000, 430100000, 1900000000]:
                self.assertTrue(lib.frequency_calibration_command(C.byref(tx), target, 2495000000,
                                                                 32000000, C.byref(command)))
                self.assertAlmostEqual(command.value - target, target * 1.100524e-6, places=2)
            for target in [30099999, 1900000001, 2400000000, 3400000000]:
                self.assertFalse(lib.frequency_calibration_command(C.byref(tx), target, 2495000000,
                                                                  32000000, C.byref(command)))
                self.assertEqual(command.value, target)

            _, atoms, _ = ee.parse(both)
            body = b''.join(raw for _, _, raw in atoms) + fixtures.atom(4, len(atoms), atoms[-1][1])
            duplicate = ee.HEADER.pack(b'R-Pi', 1, 0, len(atoms) + 1, 12 + len(body)) + body
            self.assertEqual(self.parse(lib, duplicate, direction='tx')[0], -1)
            self.assertFalse(self.parse(lib, duplicate)[1].valid)

    def test_corruption_truncation_uuid_and_absence(self):
        for lib in self.libs:
            for index in [0, 6, 8, 16, 25, len(self.image.rstrip(b'\xff'))-1]:
                bad = bytearray(self.image)
                bad[index] ^= 128
                status, cal = self.parse(lib, bytes(bad))
                self.assertEqual(status, -1)
                self.assertFalse(cal.valid)
            for size in [0, 11, 12, 50, ee.parse(self.image)[2]-1]:
                self.assertEqual(self.parse(lib, self.image[:size])[0], -1)
            self.assertEqual(self.parse(lib, self.image, 'c132d0e7-d7dd-457a-b105-4a5cd97e7e80')[0], -1)
            status, cal = self.parse(lib, self.fixture.image)
            self.assertEqual(status, 0)
            self.assertFalse(cal.valid)

    def test_valid_crc_bad_record_and_duplicate(self):
        board, atoms, _ = ee.parse(self.image)
        def rebuild(items):
            body = b''.join(fixtures.atom(kind, i, data) for i, (kind, data) in enumerate(items))
            return ee.HEADER.pack(b'R-Pi', 1, 0, len(items), 12+len(body)) + body
        items = [(kind, data) for kind, data, _ in atoms]
        for lib in self.libs:
            for offset, value in [(8, b'\x02'), (9, b'\x02'), (12, b'\0'),
                                  (44, struct.pack('<d', float('nan'))),
                                  (52, struct.pack('<d', float('inf'))),
                                  (60, struct.pack('<I', 2480000000))]:
                payload = bytearray(items[-1][1])
                payload[offset:offset+len(value)] = value
                self.assertEqual(self.parse(lib, rebuild(items[:-1]+[(4, payload)]))[0], -1, f'offset={offset}, value={value!r}, library={lib._name}')
            self.assertEqual(self.parse(lib, rebuild(items+[items[-1]]))[0], -1)

    def test_recorded_board_calibrations(self):
        baseline = SRC.parents[2] / 'docs/baselines/20261203-hif-affine-calibration'
        # Source tree is software/libcariboulite/src; repository is parents[2].
        import json
        for path in baseline.glob('*-hif-rx-affine-calibration.json'):
            source = json.loads(path.read_text())
            import uuid
            identity = uuid.UUID(source['board_uuid'])
            vendor = identity.int.to_bytes(16, 'little') + struct.pack('<HHBB', 1, 1, 1, 1) + b'VP'
            raw = fixtures.atom(1, 0, vendor)
            base = ee.HEADER.pack(b'R-Pi', 1, 0, 1, 12+len(raw)) + raw
            base += b'\xff'*(4096-len(base))
            image = ee.prepare(base, source)
            for lib in self.libs:
                self.assertEqual(self.parse(lib, image, identity)[0], 1)
        self.assertEqual(len(list(baseline.glob('*-hif-rx-affine-calibration.json'))), 2)

    @unittest.skipUnless(sys.platform.startswith('linux'), 'real radio source uses Linux headers')
    def test_radio_direction_changes_retune_the_mixer(self):
        with tempfile.TemporaryDirectory() as directory:
            binary = Path(directory) / 'tuning'
            subprocess.run([
                'cc', '-D_GNU_SOURCE', '-DZF_LOG_LEVEL=ZF_LOG_NONE', '-std=c11', '-O3',
                '-ffast-math', '-ffunction-sections', '-fdata-sections', '-I' + str(SRC),
                str(Path(__file__).with_name('test_frequency_calibration_tuning.c')),
                str(SRC / 'cariboulite_radio.c'), str(SRC / 'rx_frequency_calibration.c'),
                '-Wl,--gc-sections', '-lm', '-o', str(binary),
            ], check=True)
            subprocess.run([str(binary)], check=True, timeout=10)


if __name__ == '__main__':
    unittest.main()
