"""Verify offline delivery checksums, lossless traces, metrics and local report links."""
import argparse
import hashlib
from html.parser import HTMLParser
from pathlib import Path
import tarfile
import numpy as np
from offline_optimize import ROOT,PRESETS,read,sha,unpack_trace

class Links(HTMLParser):
    def __init__(self):super().__init__();self.paths=[]
    def handle_starttag(self,tag,attrs):
        self.paths += [value for key,value in attrs if key in ('href','src')]

def verify(root,check_source=True):
    manifest=read(root/'manifest.json');archive=root/'records.tar.gz'
    assert sha(archive)==manifest['raw_archive_sha256'],'archive SHA mismatch'
    if check_source:
        for name,expected in manifest['source_sha256'].items():assert sha(ROOT/'joint_tracking'/name)==expected,('source SHA',name)
    assert read(root/'audit.json')['all_passed']
    metrics=read(root/'metrics.json');count=0
    for tag in PRESETS:
        for name,m in metrics[tag].items():
            assert m['bounds_respected'] and not m['fault_cycles'],(tag,name,'bounds/fault')
            assert m['input_sha256'] and m['runner_sha256']==manifest['runner_sha256']
            assert abs(m['rms_all_axes_deg']-np.sqrt(np.mean(np.array(m['original_timeline']['rms_deg'])**2)))<1e-12
            assert max(m['original_timeline']['peak_deg'])==m['peak_all_axes_deg'];count+=1
    assert count==manifest['independent_cases']==88
    inputs={};blobs={};traces=0;members=0
    with tarfile.open(archive,'r:gz') as tar:
        for member in tar:
            assert member.isfile() and member.name.startswith(('offline/','source/')) and '..' not in Path(member.name).parts
            contents=tar.extractfile(member).read();members+=1
            if member.name.endswith('trace.shuffle8'):
                values=unpack_trace(contents)
                assert np.isfinite(values).all(),member.name
                assert hashlib.sha256(values.tobytes()).hexdigest()==manifest['trace_original_bin_sha256'][member.name],member.name
                traces+=1
            elif member.name.endswith(('scenario.json','input.txt','truth.npz')):blobs[member.name]=contents
            elif member.name.startswith('source/') and Path(member.name).name in manifest['source_sha256']:
                assert hashlib.sha256(contents).hexdigest()==manifest['source_sha256'][Path(member.name).name]
    assert members==manifest['raw_archive_members'] and traces==94,(members,traces)
    import json
    for name,contents in blobs.items():
        if not name.endswith('scenario.json'):continue
        meta=json.loads(contents);base=str(Path(name).parent)
        for filename,key in [('input.txt','input_sha256'),('truth.npz','truth_sha256')]:
            assert hashlib.sha256(blobs[base+'/'+filename]).hexdigest()==meta[key],(name,key)
        inputs[meta['name']]=meta['input_sha256']
    for tag in metrics:
        for name,m in metrics[tag].items():assert m['input_sha256']==inputs[name]
    page=Links();page.feed((root/'index.html').read_text())
    for path in page.paths:
        if '://' not in path and not path.startswith('#'):assert (root/path).is_file(),path
    print(f'PASS: {count} independent metrics, {traces} byte-exact traces, {len(inputs)} inputs, source/archive SHA256, all report links')

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('result',type=Path)
    parser.add_argument('--skip-source',action='store_true',help='allow verifying an older delivery against its archived sources')
    a=parser.parse_args();verify(a.result.resolve(),not a.skip_source)
