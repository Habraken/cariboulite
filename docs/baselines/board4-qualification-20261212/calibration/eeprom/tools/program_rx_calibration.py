#!/usr/bin/env python3
"""Program one prepared calibration record through an already bound Linux at24 device."""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path

import rx_calibration_eeprom as layout


def digest(data):
    return hashlib.sha256(data).hexdigest()


def read_image(fd, size):
    data = os.pread(fd, size + 1, 0)
    if len(data) != size:
        raise ValueError('EEPROM size differs from prepared image')
    return data


def changed_chunks(before, after):
    # at24 handles the physical page geometry. Limit each request to a 16-byte
    # region and omit unchanged bytes, including identity and overlay.
    for start in range(layout.HEADER.size, len(after), 16):
        stop = min(start + 16, len(after))
        changed = [i for i in range(start, stop) if before[i] != after[i]]
        if changed:
            yield changed[0], after[changed[0]:changed[-1] + 1]
    if before[:12] != after[:12]:
        yield 0, after[:12]  # Publish appended atom only after its verified data.


def validate_update(before, after, direction='RX'):
    source = layout.calibration(after, direction)
    if source is None:
        raise ValueError(f'prepared image has no {direction} calibration')
    if layout.prepare(before, source) != after:
        raise ValueError(f'prepared image contains changes beyond {direction} calibration')


def program(fd, before, after, direction='RX'):
    """Caller holds the lock and has durably saved before and after images."""
    validate_update(before, after, direction)
    if read_image(fd, len(before)) != before:
        raise ValueError('EEPROM changed after backup; no writes performed')
    for offset, chunk in changed_chunks(before, after):
        if os.pwrite(fd, chunk, offset) != len(chunk):
            raise OSError('short EEPROM write; stop and inspect backup')
        if os.pread(fd, len(chunk), offset) != chunk:
            raise OSError('EEPROM chunk verification failed; stop and inspect backup')
    for _ in range(2):
        if read_image(fd, len(after)) != after:
            raise OSError('full EEPROM verification failed; stop and inspect backup')
    return dict(before_sha256=digest(before), after_sha256=digest(after),
                board_uuid=str(layout.parse(after)[0]), changed=before != after,
                verified_readbacks=2)


def save(path, data):
    with path.open('xb') as output:
        output.write(data)
        output.flush()
        os.fsync(output.fileno())


def device_path(value):
    path = Path(value).resolve(strict=True)
    if not path.is_relative_to('/sys/devices') or path.name != 'eeprom':
        raise ValueError('device must resolve to a Linux sysfs EEPROM attribute')
    driver = path.parent / 'driver'
    if driver.resolve(strict=True).name != 'at24':
        raise ValueError('EEPROM must already be bound to the at24 driver')
    return path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('device', help='explicit /sys/bus/i2c/devices/BUS-0050/eeprom path')
    parser.add_argument('image', type=Path, help='complete prepared EEPROM image')
    parser.add_argument('--backup-dir', type=Path, required=True, help='new directory for backup, target and receipt')
    parser.add_argument('--direction', choices=layout.DIRECTION_TAGS, default='RX',
                        help='the only calibration record this update may change (default RX)')
    parser.add_argument('--write', action='store_true', help='perform writes after saving backups; otherwise preflight only')
    args = parser.parse_args()
    try:
        after = args.image.read_bytes()
        if len(after) not in (4096, 8192, 16384, 32768, 65536, 131072):
            raise ValueError('expected a complete supported EEPROM image')
        layout.calibrations(after)
        path = device_path(args.device)
        fd = os.open(path, os.O_RDWR if args.write else os.O_RDONLY)
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            before = read_image(fd, len(after))
            if read_image(fd, len(after)) != before:
                raise ValueError('two initial EEPROM reads disagree')
            validate_update(before, after, args.direction)
            args.backup_dir.mkdir(mode=0o700)
            save(args.backup_dir / 'before.bin', before)
            save(args.backup_dir / 'target.bin', after)
            receipt = dict(device=str(path), before_sha256=digest(before),
                           after_sha256=digest(after), status='preflight',
                           board_uuid=str(layout.parse(before)[0]), direction=args.direction)
            save(args.backup_dir / 'preflight.json', (json.dumps(receipt, indent=2) + '\n').encode())
            # Persist new directory entries before any device write.
            for directory in (args.backup_dir, args.backup_dir.parent):
                directory_fd = os.open(directory, os.O_RDONLY)
                try:
                    os.fsync(directory_fd)
                finally:
                    os.close(directory_fd)
            if args.write:
                receipt.update(program(fd, before, after, args.direction), status='verified')
                save(args.backup_dir / 'verified.json', (json.dumps(receipt, indent=2) + '\n').encode())
            print(json.dumps(receipt, indent=2))
        finally:
            os.close(fd)
    except (OSError, ValueError, KeyError, TypeError) as error:
        parser.exit(1, f'{error}\n')


if __name__ == '__main__':
    main()
