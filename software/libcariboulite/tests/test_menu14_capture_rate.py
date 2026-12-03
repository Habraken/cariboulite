#!/usr/bin/env python3
"""Check capture rate selection against the menu's divider protocol."""
import importlib.util
from pathlib import Path
import unittest

path = Path(__file__).resolve().parents[1] / "tools/scheduled_menu14_iq.py"
spec = importlib.util.spec_from_file_location("capture", path)
capture = importlib.util.module_from_spec(spec)
spec.loader.exec_module(capture)


class DividerMenu:
    def __init__(self, ignore_key=False):
        self.ignore_key = ignore_key
        self.rate = 4

    def send(self, key):
        if not self.ignore_key:
            self.rate = 4 / int(key, 16)

    def expect(self, text, seconds):
        display = f"TX {self.rate:g} / RX {self.rate:g} MS/s; TX/RX rate selected"
        if text not in display:
            raise RuntimeError("Rate display did not match: " + display)


class RateSelectionTest(unittest.TestCase):
    def test_supported_rates_match_menu_display(self):
        for rate in (1000000, 2000000, 4000000):
            with self.subTest(rate=rate):
                capture.select_rate(DividerMenu(), rate)

    def test_unapplied_rate_is_rejected_before_capture(self):
        with self.assertRaises(RuntimeError):
            capture.select_rate(DividerMenu(ignore_key=True), 1000000)


if __name__ == "__main__":
    unittest.main()
