#!/usr/bin/env python3
"""Exercise production CW input/clock/render paths against a stalled fake sink."""
from pathlib import Path
import subprocess
import tempfile

here = Path(__file__).resolve().parent
src = here.parent / 'src'
with tempfile.TemporaryDirectory(prefix='cw-playback-stall-') as directory:
    executable = Path(directory) / 'test'
    subprocess.run([
        'cc', '-D_GNU_SOURCE', '-std=c11', '-O3', '-ffast-math', '-Wall', '-Wextra',
        '-Werror', '-I' + str(src), str(here / 'test_cw_playback_stall.c'),
        str(src / 'cw_session.c'), str(src / 'cw_keyer.c'),
        '-Wl,--wrap=open', '-Wl,--wrap=ioctl', '-lm', '-pthread', '-o', str(executable),
    ], check=True)
    subprocess.run([str(executable)], check=True, timeout=10)
