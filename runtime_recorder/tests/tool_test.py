#!/usr/bin/env python3
import csv
import importlib.util
import json
from pathlib import Path
import select
import signal
import struct
import subprocess
import sys
import tempfile
import zlib

spec = importlib.util.spec_from_file_location('log_tool', Path(__file__).parents[1] / 'log_tool.py')
tool = importlib.util.module_from_spec(spec)
spec.loader.exec_module(tool)


def record(kind, data):
    return tool.HEADER.pack(b'RLG1', len(data), kind, zlib.crc32(struct.pack('<I', kind) + data)) + data


with tempfile.TemporaryDirectory(prefix='runtime-log-tool-') as directory:
    root = Path(directory)
    path = root / 'fixture-0.rlog'
    metadata = dict(session_id='same-session', axes=[{} for _ in range(12)])
    data = tool.BASE.pack(7, 1000000000, 4000000, 3, -1, 2, 0, 0, -42, 3, 12, 1, 14)
    for i in range(12):
        data += tool.AXIS.pack(4095, 3, 1.234 + i, -2.5, 3, 4, 5, 6, 7, 15, 39, 0, 8, 8)
    path.write_bytes(record(1, json.dumps(metadata).encode()) + record(2, data) + record(6, b'{"cycle":7,"message":"diagnostic fault"}') + record(5, b'{"reason":"disconnected"}'))
    check = tool.inspect(path)
    assert check['samples'] == 1 and check['session_complete']
    output = root / 'export.csv'
    tool.export_csv([path], output)
    with output.open() as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 1 and rows[0]['axis11_actual_pos'] == '12.234'
    assert rows[0]['controller_error'] == '-42' and rows[0]['dropped'] == '3'
    tool.export_events([path], root / 'events.jsonl')
    assert json.loads((root / 'events.jsonl').read_text())['message'] == 'diagnostic fault'
    original = path.read_bytes()
    for cut in (1, 9, 17):
        path.write_bytes(original[:-cut])
        check = tool.inspect(path)
        assert check['samples'] == 1 and not check['session_complete'] and check['issue']
    corrupted = bytearray(original)
    corrupted[tool.HEADER.size + len(json.dumps(metadata).encode()) + tool.HEADER.size + 20] ^= 1
    path.write_bytes(corrupted)
    assert tool.inspect(path)['samples'] == 0 and 'checksum_mismatch' in tool.inspect(path)['issue']
    if len(sys.argv) > 1:
        process = subprocess.Popen([sys.argv[1], 'crash_writer', str(root / 'crash')], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        try:
            assert select.select([process.stdout], [], [], 5)[0], 'writer never synced'
            assert process.stdout.readline().strip() == 'SYNCED'
            process.kill()
            process.communicate(timeout=5)
            logs = list((root / 'crash').glob('*.rlog'))
            assert logs
            check = tool.inspect(logs[0])
            assert check['samples'] > 0 and not check['session_complete']
            assert check['issue'] == 'unclean_end_cause_unknown'
            tool.export_csv(logs, root / 'crash.csv')
        finally:
            if process.poll() is None:
                process.kill()
                process.wait()
print('PASS CSV fidelity, incomplete writes, CRC corruption, SIGKILL valid-prefix recovery')
