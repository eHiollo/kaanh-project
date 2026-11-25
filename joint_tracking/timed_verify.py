"""Offline audit and deterministic raw-record packaging for timed Plan runs."""
import argparse
import csv
import gzip
import hashlib
import json
from pathlib import Path
import tarfile
import xml.etree.ElementTree as ET
import numpy as np


def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()


def verify(root,package=False,expected_cases=9,require_client=True):
    root=Path(root).resolve();rows=[];raw=[]
    source_sha=sha(root.parents[1]/'data/model_action_sample.zip')
    for path in sorted(root.glob('*/run.json')):
        folder=path.parent;run=json.loads(path.read_text());m=json.loads((folder/'metrics.json').read_text())
        assert m['verified'] and run['controller_returncode']==0,folder.name
        assert run['source_zip_sha256']==source_sha and run['single_send']
        assert run['unselected_points_sent']==0 and not run['gripper_io']
        xml=ET.parse(folder/'kaanh.virtual.xml').getroot();slaves=xml.findall('.//EthercatSlave')
        assert len(slaves)==14 and all(s.get('is_virtual')=='true' for s in slaves)
        assert xml.find('.//EthercatMaster').get('sample_period_ns')=='4000000'
        assert len(xml.findall('.//MotorConfig'))==12
        for s in ET.parse(folder/'ethercat.virtual.xml').getroot().iter():
            if s.tag=='EthercatSlave' or 'is_virtual' in s.attrib:assert s.get('is_virtual')=='true'
        sent=[json.loads(line) for line in (folder/'sent.jsonl').read_text().splitlines()]
        indices=[p['index'] for p in sent];assert len(indices)==len(set(indices))
        with np.load(folder/'trajectory.npz') as tr:
            np.testing.assert_allclose([p['target_deg'] for p in sent],tr['q'][indices],atol=1e-10)
        assert all(abs(p['scheduled_s']-p['index']/30)<1e-9 for p in sent)
        assert not any(b['implicit_pause'] for b in m['block_boundaries'])
        assert m['vendor_tg_calls_during_stream']==0 and m['model_clock_stretch_peak_s']<1e-6
        assert run['plan_sha256']==sha(root/'environment/libtimed_aj_plan.so')
        completion=m['completion']['0.1']
        rows.append(dict(name=folder.name,buffer_s=run['delay_s'],lookahead=run.get('lookahead',2),
            sent=len(sent),duration_s=run['duration_s'],position_0_1deg_s=completion['position_s'],
            settled_s=completion['settled_s'],endpoint_overshoot_deg=max(m['endpoint_overshoot_deg']) if m.get('endpoint_overshoot_deg') is not None else None,
            receiver_max_ms=m['transport']['wire_to_receiver_ms']['max'],
            rt_max_us=m['execution_cost_us']['max'],verified=True))
        raw.extend(folder/p for p in ('trajectory.npz','sent.jsonl','kaanh.virtual.xml','ethercat.virtual.xml','config_manifest.json','run.json'))
    assert len(rows)==expected_cases
    if require_client:
        smoke=json.loads((root/'client_api_smoke.json').read_text())
        assert smoke['verified'] and smoke['controller_returncode']==0
        assert smoke['plan_sha256']==sha(root/'environment/libtimed_aj_plan.so')
    for d in root.glob('*-recording'):raw.extend(p for p in d.rglob('*') if p.is_file())
    raw.extend(p for p in (root/'environment').rglob('*') if p.is_file())
    if require_client:raw.append(root/'client_api_smoke.json')
    raw=sorted(set(raw))
    with (root/'summary.csv').open('w') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n');writer.writeheader();writer.writerows(rows)
    result=dict(cases=len(rows),verified=True,source_zip_sha256=source_sha,client_api_verified=require_client,
                motion_acceptance='hardware acceptance not established; virtual software checks only',
                note='all virtual axes; bounded software behavior only; no hardware precision or vibration acceptance',cases_audit=rows)
    (root/'verification.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    if package:
        archive=root/'records.tar.gz'
        with archive.open('wb') as handle,gzip.GzipFile(filename='',mode='wb',fileobj=handle,mtime=0) as gz,tarfile.open(fileobj=gz,mode='w|') as tar:
            for p in raw:
                info=tar.gettarinfo(str(p),arcname=str(p.relative_to(root)))
                info.uid=info.gid=0;info.uname=info.gname='';info.mtime=0;info.mode=0o644
                with p.open('rb') as stream:tar.addfile(info,stream)
        manifest=dict(archive_sha256=sha(archive),file_count=len(raw),files={str(p.relative_to(root)):sha(p) for p in raw},
                      unpack='tar -xzf records.tar.gz',verification=result)
        with tarfile.open(archive,'r:gz') as tar:
            assert len(tar.getmembers())==len(raw)
            for member in tar:
                assert hashlib.sha256(tar.extractfile(member).read()).hexdigest()==manifest['files'][member.name]
        (root/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n')
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('results',type=Path);parser.add_argument('--package',action='store_true')
    parser.add_argument('--cases',type=int,default=9);parser.add_argument('--screening',action='store_true')
    a=parser.parse_args();print(json.dumps(verify(a.results,a.package,a.cases,not a.screening),ensure_ascii=False,indent=2))
