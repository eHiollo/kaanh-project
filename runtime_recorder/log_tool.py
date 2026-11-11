#!/usr/bin/env python3
"""Read CRC-checked runtime logs without modifying originals. Python stdlib only."""
import argparse
import csv
import json
from pathlib import Path
import struct
import sys
import zlib

HEADER = struct.Struct('<4sIII')
BASE = struct.Struct('<QQQQiiiiiIIII')
AXIS = struct.Struct('<II7dHHHBB')
BASE_FIELDS = ('cycle', 'monotonic_ns', 'interval_ns', 'dropped', 'robot_status',
               'op_mode', 'activate', 'motion', 'controller_error', 'valid',
               'axis_count', 'bus_link', 'slaves_responding')
AXIS_FIELDS = ('valid', 'link', 'actual_pos', 'actual_vel', 'actual_torque',
               'actual_current', 'target_pos', 'target_vel', 'target_torque',
               'control_word', 'status_word', 'error_code', 'command_mode', 'display_mode')


def records(path):
    """Yield (offset, type, payload); reject the first damaged/incomplete record."""
    with Path(path).open('rb') as stream:
        while True:
            offset = stream.tell()
            header = stream.read(HEADER.size)
            if not header:
                return
            if len(header) != HEADER.size:
                raise ValueError(f'incomplete_header at {offset}')
            magic, length, kind, checksum = HEADER.unpack(header)
            if magic != b'RLG1' or length > 1024 * 1024 or kind not in range(1, 7):
                raise ValueError(f'invalid_header at {offset}')
            data = stream.read(length)
            if len(data) != length:
                raise ValueError(f'incomplete_payload at {offset}')
            if zlib.crc32(struct.pack('<I', kind) + data) != checksum:
                raise ValueError(f'checksum_mismatch at {offset}')
            yield offset, kind, data


def decode_sample(data):
    if len(data) < BASE.size:
        raise ValueError('short sample')
    sample = dict(zip(BASE_FIELDS, BASE.unpack_from(data)))
    if sample['axis_count'] > 32 or len(data) != BASE.size + sample['axis_count'] * AXIS.size:
        raise ValueError('invalid sample size')
    sample['axes'] = [dict(zip(AXIS_FIELDS, AXIS.unpack_from(data, BASE.size + i * AXIS.size)))
                      for i in range(sample['axis_count'])]
    return sample


def inspect(path):
    result = dict(file=str(path), records=0, samples=0, valid_bytes=0,
                  trailing_bytes=0, segment_complete=False, session_complete=False,
                  metadata=None, summary=None, issue='')
    try:
        for offset, kind, data in records(path):
            if kind == 1:
                result['metadata'] = json.loads(data)
            elif kind == 2:
                decode_sample(data)
                result['samples'] += 1
            elif kind == 5:
                result['summary'] = json.loads(data)
            result['records'] += 1
            result['valid_bytes'] = offset + HEADER.size + len(data)
            result['segment_complete'] = kind in (4, 5)
            result['session_complete'] = kind == 5
    except (ValueError, UnicodeError) as error:
        result['issue'] = str(error)
    result['trailing_bytes'] = Path(path).stat().st_size - result['valid_bytes']
    if not result['segment_complete'] and not result['issue']:
        result['issue'] = 'unclean_end_cause_unknown'
    return result


def export_csv(paths, destination):
    summaries = [inspect(path) for path in paths]
    count = max((len((s['metadata'] or {}).get('axes', [])) for s in summaries), default=0)
    if count == 0:
        # Core/offline fixtures can omit axis metadata.
        for path in paths:
            try:
                for _, kind, data in records(path):
                    if kind == 2:
                        count = max(count, decode_sample(data)['axis_count'])
            except ValueError:
                pass
    fields = ['session_id', 'segment_file'] + list(BASE_FIELDS)
    fields += [f'axis{i}_{name}' for i in range(count) for name in AXIS_FIELDS]
    with Path(destination).open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fields)
        writer.writeheader()
        for path, summary in zip(paths, summaries):
            session = (summary['metadata'] or {}).get('session_id', '')
            try:
                for _, kind, data in records(path):
                    if kind != 2:
                        continue
                    row = decode_sample(data)
                    axes = row.pop('axes')
                    row.update(session_id=session, segment_file=Path(path).name)
                    for i, axis in enumerate(axes):
                        row.update({f'axis{i}_{key}': value for key, value in axis.items()})
                    writer.writerow(row)
            except ValueError as error:
                print(f'{path}: exported valid prefix; {error}', file=sys.stderr)


def export_events(paths, destination):
    with Path(destination).open('w', encoding='utf-8') as stream:
        for path in paths:
            try:
                for _, kind, data in records(path):
                    if kind == 6:
                        event = json.loads(data)
                        event['segment_file'] = Path(path).name
                        stream.write(json.dumps(event, ensure_ascii=False) + '\n')
            except ValueError as error:
                print(f'{path}: exported valid event prefix; {error}', file=sys.stderr)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=('inspect', 'export', 'events'))
    parser.add_argument('paths', type=Path, nargs='+')
    parser.add_argument('-o', '--output', type=Path)
    args = parser.parse_args()
    paths = []
    for path in args.paths:
        paths.extend(path.glob('*.rlog') if path.is_dir() else [path])
    paths.sort(key=lambda p: (p.stem.rsplit('-', 1)[0], int(p.stem.rsplit('-', 1)[-1])))
    if not paths:
        parser.error('no .rlog files found')
    if args.action == 'inspect':
        print(json.dumps([inspect(path) for path in paths], ensure_ascii=False, indent=2))
    elif args.output is None:
        parser.error('export requires --output')
    else:
        if any(args.output.resolve() == path.resolve() for path in paths):
            parser.error('output must not overwrite an input log')
        if args.action == 'events':
            export_events(paths, args.output)
        else:
            export_csv(paths, args.output)


if __name__ == '__main__':
    main()
