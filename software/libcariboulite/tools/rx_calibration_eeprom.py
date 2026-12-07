#!/usr/bin/env python3
"""Inspect or prepare EEPROM images; never opens an EEPROM device for writing."""
import argparse
import json
import math
from pathlib import Path
import struct
import uuid

DIRECTION_TAGS = {'RX': (b'CLRXCAL\0', 1), 'TX': (b'CLTXCAL\0', 2)}
# version, channel (HiF), direction, region (low converted), UUID,
# measured bounds, physical offset Hz, physical error ppm, IF Hz, reference Hz.
RECORD = struct.Struct('<8sBBBB16sQQddII')
HEADER = struct.Struct('<4sBBHI')
ATOM = struct.Struct('<HHI')


def crc16(data):
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0xa001 if crc & 1 else 0)
    return crc


def parse(image):
    if len(image) < HEADER.size:
        raise ValueError('truncated HAT header')
    magic, version, reserved, count, end = HEADER.unpack_from(image)
    if magic != b'R-Pi' or version != 1 or reserved or not HEADER.size <= end <= len(image):
        raise ValueError('invalid HAT header')
    atoms, pos = [], HEADER.size
    for index in range(count):
        if pos + ATOM.size > end:
            raise ValueError('truncated atom')
        kind, number, length = ATOM.unpack_from(image, pos)
        stop = pos + ATOM.size + length
        if number != index or length < 2 or stop > end:
            raise ValueError('invalid atom length or sequence')
        raw = image[pos:stop]
        if crc16(raw[:-2]) != struct.unpack('<H', raw[-2:])[0]:
            raise ValueError('atom CRC mismatch')
        atoms.append((kind, raw[8:-2], raw))
        pos = stop
    if pos != end:
        raise ValueError('HAT length mismatch')
    vendors = [data for kind, data, _ in atoms if kind == 1]
    if len(vendors) != 1 or len(vendors[0]) < 22:
        raise ValueError('expected one vendor identity atom')
    vendor = vendors[0]
    if len(vendor) != 22 + vendor[20] + vendor[21]:
        raise ValueError('invalid vendor strings')
    board = uuid.UUID(int=int.from_bytes(vendor[:16], 'little'))
    return board, atoms, end


def encode(source, board):
    if uuid.UUID(source['board_uuid']) != board:
        raise ValueError('calibration UUID differs from EEPROM identity')
    direction = source['direction']
    if direction not in DIRECTION_TAGS or (source['channel'], source['conversion_region']) != (
            'HiF', 'low converted, external mixer LO minus fixed RF24 IF'):
        raise ValueError('unsupported calibration scope')
    low, high = source['measured_reference_range_hz']
    offset = source['actual_tuner_model']['offset_hz']
    ppm = source['actual_tuner_model']['error_ppm']
    if not (isinstance(low, int) and isinstance(high, int) and 0 < low < high < 2385000000):
        raise ValueError('invalid measured range')
    if not all(math.isfinite(x) for x in (offset, ppm)) or abs(offset) > 1e6 or abs(ppm) > 1000:
        raise ValueError('invalid calibration coefficients')
    magic, direction_id = DIRECTION_TAGS[direction]
    return RECORD.pack(magic, 1, 1, direction_id, 1, board.bytes, low, high, offset, ppm,
                       2495000000, 32000000)


def decode(payload, board, direction_name):
    if len(payload) != RECORD.size:
        raise ValueError('invalid calibration record size')
    magic, version, channel, direction, region, identity, low, high, offset, ppm, intermediate, reference = RECORD.unpack(payload)
    expected_magic, expected_direction = DIRECTION_TAGS[direction_name]
    if (magic, version, channel, direction, region) != (expected_magic, 1, 1, expected_direction, 1):
        raise ValueError('unsupported calibration record')
    source = dict(board_uuid=str(uuid.UUID(bytes=identity)), channel='HiF', direction=direction_name,
                  conversion_region='low converted, external mixer LO minus fixed RF24 IF',
                  measured_reference_range_hz=[low, high],
                  actual_tuner_model=dict(offset_hz=offset, error_ppm=ppm))
    if encode(source, board) != payload:
        raise ValueError('unsupported IF or reference clock')
    return source


def calibrations(image):
    board, atoms, _ = parse(image)
    result = {}
    for direction, (magic, _) in DIRECTION_TAGS.items():
        records = [data for kind, data, _ in atoms if kind == 4 and data.startswith(magic)]
        if len(records) > 1:
            raise ValueError(f'duplicate {direction} calibration records')
        if records:
            result[direction] = decode(records[0], board, direction)
    return result


def calibration(image, direction='RX'):
    return calibrations(image).get(direction)


def prepare(image, source):
    board, atoms, end = parse(image)
    calibrations(image)  # Reject corrupt or unsupported existing calibration records.
    payload = encode(source, board)
    magic, _ = DIRECTION_TAGS[source['direction']]
    matches = [i for i, (kind, data, _) in enumerate(atoms) if kind == 4 and data.startswith(magic)]
    index = matches[0] if matches else len(atoms)
    raw = ATOM.pack(4, index, len(payload) + 2) + payload
    raw += struct.pack('<H', crc16(raw))
    chunks = [a[2] for a in atoms]
    if matches:
        chunks[index] = raw
    else:
        chunks.append(raw)
    body = b''.join(chunks)
    new_end = HEADER.size + len(body)
    if new_end > len(image):
        raise ValueError('insufficient EEPROM capacity')
    # Never overwrite nonblank data outside the declared HAT image.
    if new_end > end and any(b != 255 for b in image[end:new_end]):
        raise ValueError('nonblank EEPROM tail would be overwritten')
    result = HEADER.pack(b'R-Pi', 1, 0, len(chunks), new_end) + body + image[new_end:]
    calibrations(result)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('image', type=Path)
    parser.add_argument('--calibration', type=Path)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--direction', choices=DIRECTION_TAGS,
                        help='record to display (default RX, or the input record direction when preparing)')
    args = parser.parse_args()
    if bool(args.calibration) != bool(args.output):
        parser.error('--calibration and --output must be supplied together')
    try:
        image = args.image.read_bytes()
        direction = args.direction
        if args.output:
            source = json.loads(args.calibration.read_text())
            direction = direction or source['direction']
            result = prepare(image, source)
            with args.output.open('xb') as output:
                output.write(result)
            image = result
        print(json.dumps(calibration(image, direction or 'RX'), indent=2))
    except (ValueError, KeyError, TypeError, OSError, struct.error) as error:
        parser.exit(1, f'{error}\n')


if __name__ == '__main__':
    main()
