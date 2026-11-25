"""Offline integrity audit and summary export; never contacts a controller."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np


def verify(root):
    root = Path(root)
    source = root.parents[1] / 'data/model_action_sample.zip'
    source_sha = hashlib.sha256(source.read_bytes()).hexdigest()
    rows, audit = [], []
    for path in sorted(root.glob('*/run.json')):
        folder = path.parent
        run = json.loads(path.read_text())
        metrics = json.loads((folder / 'metrics.json').read_text())
        recording = root / run['recording_directory']
        obs = json.loads((recording / 'observer.json').read_text())
        assert not obs['overflow'], folder.name
        assert obs['virtual_feedback'] and not obs['production_feedback_valid'], folder.name
        assert run['source_zip_sha256'] == source_sha, folder.name
        assert run['unselected_points_sent'] == 0 and not run['gripper_io'], folder.name
        xml = ET.parse(folder / 'kaanh.virtual.xml').getroot()
        slaves = xml.findall('.//EthercatSlave')
        assert len(slaves) == 14 and all(s.get('is_virtual') == 'true' for s in slaves), folder.name
        assert xml.find('.//EthercatMaster').get('sample_period_ns') == '4000000', folder.name
        assert len(xml.findall('.//MotorConfig')) == 12, folder.name
        assert run.get('controller_returncode') == 0, folder.name
        count = 0
        if 'origin_monotonic_ns' in run:
            assert metrics['registration_matches'], folder.name
            packets = [json.loads(x) for x in (folder / 'sent.jsonl').read_text().splitlines()]
            count = len(packets)
            if run['case']['mode'] == 'raw30':
                with np.load(folder / 'trajectory.npz') as tr:
                    indices = [round(p['scheduled_s'] * 30) for p in packets]
                    assert len(indices) == len(set(indices)), folder.name
                    np.testing.assert_allclose([p['target_deg'] for p in packets], tr['q'][indices], atol=1e-10)
                    if run['case']['disturbance'] == 'none':
                        assert indices == list(range(20 * run['case']['blocks'])), folder.name
                assert metrics['recommendation_eligible_input'], folder.name
            assert metrics['packet_processing'].get('processed_targets_match_sent_prefix'), folder.name
            if run['run_status'] == 'recorded':
                assert run['all_packets_processed'], folder.name
        c = metrics.get('completion', {}).get('0.1', {})
        pp = metrics.get('packet_processing', {})
        rows.append(dict(name=folder.name, mode=run['case']['mode'],
                         status=run['run_status'], packets=count,
                         single_send_candidate=run['case']['mode'] == 'raw30',
                         deadline_s=metrics.get('deadline_s'),
                         input_complete_s=metrics.get('all_targets_available_s'),
                         endpoint_error_deg=metrics.get('endpoint_error_at_deadline_deg'),
                         position_0_1deg_s=c.get('first_sustained_s'), settled_s=c.get('settled_s'),
                         settled_within_deadline=c.get('settled_within_deadline'),
                         tg_median_ms=pp.get('tg_insert_ms', {}).get('median'),
                         tg_max_ms=pp.get('tg_insert_ms', {}).get('max'),
                         sampling_valid=metrics.get('sampling_acceptance_valid')))
        audit.append(dict(name=folder.name, observer_sha256=run['observer_sha256'],
                          run_status=run['run_status'], timed_replay_started='origin_monotonic_ns' in run))
    assert rows, 'no results'
    with (root / 'summary.csv').open('w') as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
    result = dict(cases=len(rows), integrity_passed=True,
                  recorded=sum(r['status'] == 'recorded' for r in rows),
                  failed=sum(r['status'] == 'failed' for r in rows),
                  source_zip_sha256=source_sha, cases_audit=audit,
                  note='integrity passed is not a motion-performance pass; failed experiments retained')
    (root / 'verification.json').write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('results', type=Path)
    args = parser.parse_args()
    print(json.dumps(verify(args.results.resolve()), ensure_ascii=False, indent=2))
