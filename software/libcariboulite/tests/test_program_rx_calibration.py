import importlib.util
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import test_rx_calibration_eeprom as fixtures

ee = fixtures.ee

sys.modules['rx_calibration_eeprom'] = ee
SPEC = importlib.util.spec_from_file_location('program', Path(__file__).parents[1] / 'tools/program_rx_calibration.py')
writer = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(writer)


class ProgrammingTests(unittest.TestCase):
    def setUp(self):
        fixture = fixtures.CalibrationTests()
        fixture.setUp()
        self.before = fixture.image
        self.after = ee.prepare(self.before, fixture.source)
        self.source = fixture.source
        self.tx_source = fixture.tx_source
        self.device = tempfile.TemporaryFile()
        self.addCleanup(self.device.close)
        self.device.write(self.before)
        self.device.flush()
        self.fd = self.device.fileno()

    def test_append_header_last_and_full_readback(self):
        writes = []
        original = writer.os.pwrite
        def record(fd, data, offset):
            writes.append((offset, data))
            return original(fd, data, offset)
        with patch.object(writer.os, 'pwrite', side_effect=record):
            receipt = writer.program(self.fd, self.before, self.after)
        self.assertEqual(writes[-1], (0, self.after[:12]))
        self.assertTrue(all(offset >= ee.parse(self.before)[2] for offset, _ in writes[:-1]))
        self.assertEqual(writer.read_image(self.fd, 4096), self.after)
        self.assertEqual(receipt['verified_readbacks'], 2)

    def test_replacement_and_noop(self):
        writer.program(self.fd, self.before, self.after)
        self.source['actual_tuner_model']['offset_hz'] = -300
        replacement = ee.prepare(self.after, self.source)
        self.assertTrue(writer.program(self.fd, self.after, replacement)['changed'])
        with patch.object(writer.os, 'pwrite') as write:
            self.assertFalse(writer.program(self.fd, replacement, replacement)['changed'])
            write.assert_not_called()

    def test_tx_write_cannot_modify_rx(self):
        writer.program(self.fd, self.before, self.after)
        target = ee.prepare(self.after, self.tx_source)
        other_rx = dict(self.source, actual_tuner_model=dict(offset_hz=-300, error_ppm=-1.0))
        with patch.object(writer.os, 'pwrite') as write:
            with self.assertRaisesRegex(ValueError, 'beyond RX calibration'):
                writer.program(self.fd, self.after, target)
            with self.assertRaisesRegex(ValueError, 'beyond TX calibration'):
                writer.program(self.fd, self.after, ee.prepare(target, other_rx), 'TX')
            write.assert_not_called()
        self.assertTrue(writer.program(self.fd, self.after, target, 'TX')['changed'])
        self.assertEqual(ee.calibration(writer.read_image(self.fd, 4096)), self.source)

    def test_stale_backup_and_unrelated_changes_rejected(self):
        writer.os.pwrite(self.fd, b'X', 4095)
        with patch.object(writer.os, 'pwrite') as write:
            with self.assertRaisesRegex(ValueError, 'changed after backup'):
                writer.program(self.fd, self.before, self.after)
            write.assert_not_called()
        bad = self.after[:-1] + b'X'
        with self.assertRaisesRegex(ValueError, 'beyond RX calibration'):
            writer.validate_update(self.before, bad)

    def test_short_write_stops_before_header(self):
        with patch.object(writer.os, 'pwrite', return_value=0) as write:
            with self.assertRaisesRegex(OSError, 'short EEPROM write'):
                writer.program(self.fd, self.before, self.after)
            self.assertEqual(write.call_count, 1)
            self.assertNotEqual(write.call_args.args[2], 0)

    def test_readback_failure_stops_before_header(self):
        with patch.object(writer.os, 'pwrite', side_effect=lambda fd, data, offset: len(data)) as write:
            with self.assertRaisesRegex(OSError, 'chunk verification failed'):
                writer.program(self.fd, self.before, self.after)
            self.assertEqual(write.call_count, 1)
            self.assertNotEqual(write.call_args.args[2], 0)

    def test_size_mismatch(self):
        with self.assertRaisesRegex(ValueError, 'size differs'):
            writer.read_image(self.fd, 8192)

    def test_refuses_regular_file_as_device(self):
        with tempfile.NamedTemporaryFile() as file:
            with self.assertRaisesRegex(ValueError, 'sysfs EEPROM'):
                writer.device_path(file.name)


if __name__ == '__main__':
    unittest.main()
