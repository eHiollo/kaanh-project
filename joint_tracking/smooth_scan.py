"""Validate screened smoothness candidates in fresh all-virtual SDK instances."""
import argparse
import json
from pathlib import Path
import shutil
from prepare import ROOT
from timed_replay import run
from timed_analyze import analyze
from smoothness import evaluate


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('results',type=Path);a=parser.parse_args()
    root=a.results.resolve();root.mkdir(parents=True,exist_ok=False)
    environment=root/'environment';environment.mkdir()
    for p in [ROOT/'build/joint-tracking/libtimed_aj_plan.so',ROOT/'build/joint-tracking/libjoint_tracking_observer.so',ROOT/'joint_tracking/timed_core.hpp',ROOT/'joint_tracking/timed_plan.cpp']:
        shutil.copy2(p,environment/p.name)
    for name,omega,jerk in [('ff_off_w35',35,5000),('balanced_w30',30,5000),('smooth_w25',25,2500)]:
        print('RUN '+name,flush=True)
        result=run(root/name,omega=omega,jerk=jerk,velocity_ff=0,acceleration_ff=0)
        assert result['run_status']=='recorded',result.get('failure')
        m=analyze(root/name);assert m['verified']
        s=evaluate(root/name);(root/name/'smoothness.json').write_text(json.dumps(s,ensure_ascii=False,indent=2)+'\n')
        print(json.dumps(dict(name=name,settled_s=s['settled_s'],overshoot=max(s['endpoint_overshoot_deg']),jerk_rms=s['jerk_rms_all_axes_deg_s3'],high_frequency=s['velocity_above_10hz_rms_all_axes_deg_s'],rms=s['original_timeline_rms_all_axes_deg'],lag_ms=s['lag_estimate_ms']),ensure_ascii=False),flush=True)
