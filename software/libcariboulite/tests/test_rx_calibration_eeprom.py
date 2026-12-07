import importlib.util
from pathlib import Path
import struct
import unittest
import uuid

SPEC = importlib.util.spec_from_file_location('eeprom', Path(__file__).parents[1] / 'tools/rx_calibration_eeprom.py')
ee = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(ee)


def atom(kind, index, data):
    raw = ee.ATOM.pack(kind, index, len(data) + 2) + data
    return raw + struct.pack('<H', ee.crc16(raw))


class CalibrationTests(unittest.TestCase):
    def setUp(self):
        self.board = uuid.UUID('36b67ac4-b313-4369-99bd-4b3e09caabfa')
        vendor = self.board.int.to_bytes(16, 'little') + struct.pack('<HHBB', 1, 1, 1, 1) + b'VP'
        self.atoms = atom(1, 0, vendor) + atom(3, 1, b'overlay') + atom(4, 2, b'unrelated')
        self.end = 12 + len(self.atoms)
        self.image = ee.HEADER.pack(b'R-Pi', 1, 0, 3, self.end) + self.atoms
        self.image += b'\xff' * (4096 - len(self.image))
        self.source = dict(board_uuid=str(self.board), channel='HiF', direction='RX',
                           conversion_region='low converted, external mixer LO minus fixed RF24 IF',
                           measured_reference_range_hz=[160700000, 1124900000],
                           actual_tuner_model=dict(offset_hz=-278.4004468204509, error_ppm=-1.018542574236873))
        self.tx_source = dict(self.source, direction='TX',
                              measured_reference_range_hz=[30100000, 1900000000],
                              actual_tuner_model=dict(offset_hz=0.0, error_ppm=-1.1005241645771606))

    def test_roundtrip_preserves_identity_overlay_and_tail(self):
        image = ee.prepare(self.image, self.source)
        self.assertEqual(ee.calibration(image), self.source)
        self.assertEqual(image[12:self.end], self.atoms)
        end = ee.parse(image)[2]
        self.assertEqual(image[end:], self.image[end:])
        self.assertEqual(len(image), 4096)
        self.assertEqual(ee.prepare(image, self.source), image)

    def test_replacement(self):
        first = ee.prepare(self.image, self.source)
        self.source['actual_tuner_model']['offset_hz'] = -300
        second = ee.prepare(first, self.source)
        self.assertEqual(ee.calibration(second), self.source)
        self.assertEqual(ee.parse(second)[2], ee.parse(first)[2])

    def test_tx_append_and_replacement_preserve_rx_atom(self):
        rx_image = ee.prepare(self.image, self.source)
        both = ee.prepare(rx_image, self.tx_source)
        rx_end = ee.parse(rx_image)[2]
        self.assertEqual(both[12:rx_end], rx_image[12:rx_end])
        self.assertEqual(ee.calibrations(both), {'RX': self.source, 'TX': self.tx_source})
        self.assertEqual(ee.prepare(both, self.tx_source), both)
        updated = dict(self.tx_source, actual_tuner_model=dict(offset_hz=0.0, error_ppm=-1.2))
        replacement = ee.prepare(both, updated)
        self.assertEqual(replacement[12:rx_end], rx_image[12:rx_end])
        self.assertEqual(ee.calibrations(replacement), {'RX': self.source, 'TX': updated})

    def test_rejects_bad_crc_and_lengths(self):
        for position in (20, 8, 16):
            image = bytearray(self.image)
            image[position] ^= 128
            with self.assertRaises(ValueError):
                ee.prepare(image, self.source)

    def test_rejects_wrong_board_scope_and_nan(self):
        for key, value in [('board_uuid', str(uuid.uuid4())), ('direction', 'other')]:
            with self.assertRaises(ValueError):
                ee.prepare(self.image, dict(self.source, **{key: value}))
        self.source['actual_tuner_model']['offset_hz'] = float('nan')
        with self.assertRaises(ValueError):
            ee.prepare(self.image, self.source)

    def test_rejects_full_or_nonblank_tail(self):
        for image in (self.image[:self.end], self.image[:self.end] + b'X' * (4096 - self.end)):
            with self.assertRaises(ValueError):
                ee.prepare(image, self.source)

    def test_crc_known_vector(self):
        self.assertEqual(ee.crc16(b'123456789'), 0xbb3d)


if __name__ == '__main__':
    unittest.main()
