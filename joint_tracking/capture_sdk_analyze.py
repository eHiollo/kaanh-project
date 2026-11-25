"""Inspect native SDK virtual captures; source times use actual RT injection."""
import argparse,json
from pathlib import Path
import numpy as np


def main():
 p=argparse.ArgumentParser();p.add_argument('directory',type=Path);p.add_argument('--output',type=Path);args=p.parse_args();root=args.directory
 meta=json.loads((root/'capture_virtual.json').read_text());rows=[]
 for run in meta['runs']:
  sid=run['status']['stream_id'];s=json.loads((root/f'stream_{sid}_status.json').read_text())
  events=np.genfromtxt(root/f'stream_{sid}_events.csv',delimiter=',',names=True);a=np.genfromtxt(root/f'stream_{sid}_cycles.csv',delimiter=',',names=True)
  assert len(events)==30 and s['received']==30 and s['consumed']==30 and s['reason']==0 and not s['overflow']
  assert s['feedback_source']=='virtual' and all(s['virtual_axes'])
  assert np.all(np.diff(a['count'])==1)
  pos,vel,acc=(np.rad2deg(np.column_stack([a[f'{prefix}{j}'] for j in range(12)])) for prefix in ('target','velocity','acceleration'))
  goal=np.rad2deg(np.array([events[f'pos{j}'][-1] for j in range(12)]));last=events['end_ns'][-1];tail=np.flatnonzero(a['monotonic_ns']>=last)
  slow=np.max(abs(vel[tail]),axis=1)<=.5;bad=np.flatnonzero(~slow);first=bad[-1]+1 if len(bad) else 0
  stop_ms=float((a['monotonic_ns'][tail[first]]-last)*1e-6) if first<len(tail) else None
  direction=np.sign(np.array([events[f'pos{j}'][-1]-events[f'pos{j}'][-4] for j in range(12)]))
  return_deg=float(np.max((np.sum(abs(np.diff(pos[tail],axis=0)),axis=0)-abs(pos[tail[-1]]-pos[tail[0]]))/2))
  limits=s['motion_limits'];tol=1e-7
  assert np.all(vel<=np.array(limits['velocity_max_deg_s'])+tol) and np.all(vel>=np.array(limits['velocity_min_deg_s'])-tol)
  assert np.all(acc<=np.array(limits['acceleration_max_deg_s2'])+tol) and np.all(acc>=np.array(limits['acceleration_min_deg_s2'])-tol)
  assert np.all(abs(np.diff(acc,axis=0)/.004)<=np.array(limits['jerk_max_deg_s3'])+tol)
  row=dict(preset=run['preset'],stream_id=sid,points=len(events),virtual_only=True,end_received=s['end_received'],stop_after_last_injection_ms=stop_ms,command_duration_s=float((a['monotonic_ns'][-1]-events['end_ns'][0])*1e-9),end_error_deg_max=float(np.max(abs(pos[-1]-goal))),axis_end_errors_deg=(pos[-1]-goal).tolist(),return_deg=return_deg,overshoot_deg=float(np.max(np.maximum((pos[tail]-goal)*direction,0))),max_velocity_deg_s=float(np.max(abs(vel))),max_acceleration_deg_s2=float(np.max(abs(acc))),max_jerk_deg_s3=float(np.max(abs(np.diff(acc,axis=0)/.004))),max_cycle_cost_us=float(a['cost_ns'].max()/1000),reason=s['reason'],overflow=s['overflow'],parameter_policy=s['parameter_policy'],actual_parameters=s['parameters'])
  if s['parameters']['endpoint_capture_mode']:
   assert row['end_error_deg_max']<=s['parameters']['endpoint_tolerance_deg']+1e-7
   assert np.max(abs(vel[-1]))==0 and np.max(abs(acc[-1]))==0
  rows.append(row);print(json.dumps(row),flush=True)
 (args.output or root/'capture_sdk_metrics.json').write_text(json.dumps(rows,ensure_ascii=False,indent=2)+'\n')


if __name__=='__main__':main()
