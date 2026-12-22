#!/usr/bin/env python3
"""Run the vermagic check script with mocked uname/modinfo/find; never touch the system."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

DRIVER = Path(__file__).resolve().parents[1]
STUB = r'''#!/usr/bin/env python3
import os, pathlib, sys
name = pathlib.Path(sys.argv[0]).name
args = sys.argv[1:]
case = os.environ['CASE']
if name == 'uname':
    print('test-kernel')
elif name == 'modinfo':
    release = args[args.index('-k') + 1]
    if case == 'match':
        print('test-kernel SMP preempt mod_unload ')
    elif case == 'mismatch':
        print('old-kernel SMP preempt mod_unload ')
    else:
        sys.exit(1)
elif name == 'find':
    if case == 'other-kernel':
        print('/fake/lib/modules/old-kernel/kernel/drivers/char/broadcom')
'''

with tempfile.TemporaryDirectory(prefix='cariboulite vermagic check ') as tmp:
    root = Path(tmp)
    script = root / 'smi_stream_vermagic_check.sh'
    shutil.copy2(DRIVER / 'smi_stream_vermagic_check.sh', script)
    bin_dir = root / 'bin'
    bin_dir.mkdir()
    for name in ('uname', 'modinfo', 'find'):
        tool = bin_dir / name
        tool.write_text(STUB)
        tool.chmod(0o755)
    modules_load_conf = root / 'smi_stream_mod.conf'
    modules_dir = root / 'lib.modules'
    modules_dir.mkdir()
    base_env = dict(os.environ, PATH=f'{bin_dir}:{os.environ["PATH"]}',
                    SMI_STREAM_MODULES_LOAD_CONF=str(modules_load_conf),
                    SMI_STREAM_MODULES_DIR=str(modules_dir))

    def run(case):
        env = dict(base_env, CASE=case)
        return subprocess.run(['bash', str(script)], env=env,
                              capture_output=True, text=True)

    # Driver not installed: no boot-load config, silent success.
    result = run('not-installed')
    assert result.returncode == 0, result
    assert result.stdout == '' and result.stderr == '', result
    print('PASS: not-installed')

    modules_load_conf.write_text('smi_stream_dev\n')

    # Matching vermagic: silent success.
    result = run('match')
    assert result.returncode == 0, result
    assert result.stdout == '' and result.stderr == '', result
    print('PASS: match')

    # Vermagic of another kernel: warning with rebuild instructions.
    result = run('mismatch')
    assert result.returncode == 1, result
    assert 'does not match the running kernel test-kernel' in result.stderr, result.stderr
    assert './driver/install.sh install' in result.stderr, result.stderr
    print('PASS: mismatch')

    # Module installed only for another kernel.
    result = run('other-kernel')
    assert result.returncode == 1, result
    assert 'installed under /fake/lib/modules/old-kernel' in result.stderr, result.stderr
    assert './driver/install.sh install' in result.stderr, result.stderr
    print('PASS: other-kernel')

    # No module anywhere.
    result = run('missing')
    assert result.returncode == 1, result
    assert 'no module is installed for the running kernel test-kernel' in result.stderr, result.stderr
    assert './driver/install.sh install' in result.stderr, result.stderr
    print('PASS: missing')

print('VerMagic check script checks passed')
