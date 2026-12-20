#!/usr/bin/env python3
"""Run the actual shared radio transition code with mocked hardware."""
from pathlib import Path
import subprocess
import tempfile

here = Path(__file__).resolve().parent
src = here.parent / 'src'
with tempfile.TemporaryDirectory(prefix='radio-pa-lifecycle-') as directory:
    binary = Path(directory) / 'test'
    subprocess.run([
        'cc', '-D_GNU_SOURCE', '-DZF_LOG_LEVEL=ZF_LOG_NONE', '-std=c11', '-O3',
        '-ffast-math', '-ffunction-sections', '-fdata-sections', '-I' + str(src),
        str(here / 'test_radio_pa_lifecycle.c'), str(src / 'cariboulite_radio.c'),
        str(src / 'rx_frequency_calibration.c'), '-Wl,--gc-sections',
        '-Wl,--wrap=nanosleep', '-lm', '-o', str(binary),
    ], check=True)
    subprocess.run([str(binary)], check=True, timeout=10)
