"""Review or apply the EEPROM-only RX and TX update for reconstruction #4."""
import argparse
import ctypes
import hashlib
import json
import os
from pathlib import Path
import platform
import subprocess
import sys

RUN = Path(__file__).resolve().parent
REPO = Path('/home/pi/src/cariboulite')
TOOLS = RUN / 'tools'
UUID = 'c2440a8d-3852-4c44-b96f-1b64a962e7dc'
HOST = 'pi0b-trixie'
EEPROM = Path('/sys/bus/i2c/devices/0-0050/eeprom')
INITIAL_HASH = 'a191dd25f1cb569fe3315132346fb334869edc88c4061f8d3ab7e59d528646e4'
FINAL_HASH = '62d588973104ac224334a429285e4f139a7d9d05fcadca26422f17a6c744606a'
SDK_PATHS = (Path('/usr/local/lib/libcariboulite.so'), REPO/'build/libcariboulite.so')
SDK_HASH = '337f795fba874217c2a817d49bfd1bf579c4af9f7a9829094b11f5cca2f537c7'
sys.path.insert(0,str(TOOLS))
import program_rx_calibration as writer
import rx_calibration_eeprom as layout

def require(condition, message):
    if not condition:
        raise RuntimeError(message)

def sha(data):
    return hashlib.sha256(data).hexdigest()

def verified_images():
    require(platform.node()==HOST, 'Wrong Pi host')
    board = Path('/proc/device-tree/hat/uuid').read_bytes().rstrip(b'\0').decode()
    require(board==UUID, 'Wrong board UUID in boot device tree')
    for cmdline in Path('/proc').glob('[0-9]*/cmdline'):
        try:
            executable = Path(cmdline.read_bytes().split(b'\0', 1)[0].decode(errors='replace')).name
        except (OSError, ValueError):
            continue
        require(executable not in ('cariboulite_radio_backend', 'cariboulite_test_app', 'test_app'),
                'Radio application still running')
    dev = writer.device_path(EEPROM)
    plan = json.loads((RUN/'plan.json').read_text())
    require((plan['host'],plan['board_uuid'],plan['eeprom'])==(HOST,UUID,str(EEPROM)), 'Wrong plan identity')
    files = ('before.bin','with-rx.bin','with-rx-tx.bin')
    images = [ (RUN/name).read_bytes() for name in files ]
    require(sha(images[0])==INITIAL_HASH and str(layout.parse(images[0])[0])==UUID, 'Wrong initial EEPROM')
    require(all(sha(image)==plan['image_sha256'][name] for name,image in zip(files,images)),
            'Prepared image hash differs from plan')
    require(sha(images[-1])==FINAL_HASH, 'Unexpected final EEPROM target')
    require(layout.calibrations(images[-1])==plan['decoded'] and set(plan['decoded'])=={'RX','TX'},
            'Final image does not match both reviewed records')
    writer.validate_update(images[0],images[1],'RX')
    writer.validate_update(images[1],images[2],'TX')
    require(all(sha(p.read_bytes())==SDK_HASH for p in SDK_PATHS), 'Calibration-capable SDK differs from verified build')
    return dev,plan,images

def read_twice(dev, expectation):
    fd=os.open(dev,os.O_RDONLY)
    try:
        for i in range(2):
            require(writer.read_image(fd,len(expectation))==expectation, f'EEPROM image mismatch on read {i+1}')
    finally:
        os.close(fd)

def apply(dev,plan,images):
    require(os.geteuid()==0,'EEPROM write requires local sudo on pi0b')
    require(not any((RUN/n).exists() for n in ('rx-preflight','rx-write','tx-preflight','tx-write')),
            'A previous attempt exists. Inspect its receipt and current EEPROM before recovery.')
    with Path('/dev/smi').open('r+b',buffering=0):
        for direction,start,after,name in zip(('RX','TX'),images,images[1:],('with-rx.bin','with-rx-tx.bin')):
            read_twice(dev,start)
            args=[sys.executable,str(TOOLS/'program_rx_calibration.py'),str(EEPROM),str(RUN/name),'--direction',direction]
            preflight=RUN/f'{direction.lower()}-preflight'
            subprocess.run([*args,'--backup-dir',str(preflight)],check=True)
            reviewed=json.loads((preflight/'preflight.json').read_text())
            require((reviewed['board_uuid'],reviewed['before_sha256'],reviewed['after_sha256'])==
                    (UUID,sha(start),sha(after)), 'Live preflight hashes differ from reviewed plan')
            read_twice(dev,start)
            receipt=RUN/f'{direction.lower()}-write'
            subprocess.run([*args,'--backup-dir',str(receipt),'--write'],check=True)
            confirmed=json.loads((receipt/'verified.json').read_text())
            require(confirmed['verified_readbacks']==2 and confirmed['after_sha256']==sha(after),
                    'Missing repeated write readback')
        read_twice(dev,images[-1])
    print(json.dumps(dict(status='EEPROM programmed',board_uuid=UUID,final_sha256=sha(images[-1]),
                          sdk_verification='Run --verify as pi'),indent=2))

class Calibration(ctypes.Structure):
    _fields_=[('valid',ctypes.c_bool),('min_hz',ctypes.c_uint64),('max_hz',ctypes.c_uint64),
              ('offset_hz',ctypes.c_double),('error_ppm',ctypes.c_double)]

class RecordPair(ctypes.Structure):
    _fields_=[('rx',Calibration),('tx',Calibration)]

def verify(dev,plan,images):
    read_twice(dev,images[-1])
    decoded=layout.calibrations(images[-1])
    for path in SDK_PATHS:
        lib=ctypes.CDLL(str(path))
        load=lib.frequency_calibrations_load
        load.argtypes=(ctypes.c_char_p,ctypes.POINTER(RecordPair))
        pair=RecordPair()
        require(load(UUID.encode(),ctypes.byref(pair))==1, f'SDK load failed: {path}')
        for direction in ('RX','TX'):
            actual=getattr(pair,direction.lower())
            record=decoded[direction]
            model=record['actual_tuner_model']
            require(actual.valid and [actual.min_hz,actual.max_hz]==record['measured_reference_range_hz']
                    and actual.offset_hz==model['offset_hz'] and actual.error_ppm==model['error_ppm'],
                    f'SDK readback mismatch for {direction}: {path}')
    boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip()
    print(json.dumps(dict(status='verified',host=HOST,board_uuid=UUID,boot_id=boot_id,
                          uid=os.geteuid(),eeprom_sha256=sha(images[-1]),readbacks=2,
                          decoded=decoded,sdk_sha256=SDK_HASH),indent=2))

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    mode=parser.add_mutually_exclusive_group()
    mode.add_argument('--apply',action='store_true')
    mode.add_argument('--verify',action='store_true')
    args=parser.parse_args()
    dev,plan,images=verified_images()
    if args.apply:
        apply(dev,plan,images)
    elif args.verify:
        verify(dev,plan,images)
    else:
        read_twice(dev,images[0])
        print(json.dumps(plan,indent=2))

if __name__=='__main__':
    main()
