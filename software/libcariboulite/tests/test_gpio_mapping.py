#!/usr/bin/env python3
"""Compile the actual GPIO mapper with fake device calls; no hardware needed."""
from pathlib import Path
import subprocess
import tempfile

here=Path(__file__).resolve().parent
source=here.parent/'src/io_utils/rpi/rpi.c'
with tempfile.TemporaryDirectory(prefix='gpio-mapping-') as directory:
    directory=Path(directory)
    oracle=directory/'oracle.o'
    subprocess.run(['cc','-std=c11','-O3','-Wall','-Wextra','-Werror','-c',str(here/'test_gpio_mapping.c'),'-o',str(oracle)],check=True)
    for name,flags in [('strict',[]),('production',['-ffast-math','-fno-math-errno','-funroll-loops'])]:
        obj=directory/(name+'.o');binary=directory/name
        subprocess.run(['cc','-std=gnu11','-O3',*flags,'-Dopen=test_open','-Dmmap=test_mmap','-Dclose=test_close','-c',str(source),'-o',str(obj)],check=True)
        subprocess.run(['cc',str(obj),str(oracle),'-o',str(binary)],check=True)
        subprocess.run([str(binary)],check=True,timeout=10)
