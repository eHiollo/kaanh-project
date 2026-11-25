"""Joint position-band AND low-speed completion on original block wall time."""
from pathlib import Path
import json
import numpy as np


def main():
 data=np.load('joint_tracking/results/tail-20261125/replay_input.npz');et,q=data['event_times'],data['positions'];out={}
 for name,file,tol in [('capture_fast','always450_t05.csv',.5),('capture_direct','always450_t03.csv',.3),('capture_hold','gap450_t05.csv',.5)]:
  a=np.genfromtxt(Path('build/endpoint-capture')/file,delimiter=',',names=True);t=a['t']
  p=np.rad2deg(np.column_stack([a[f'p{j}'] for j in range(12)]));v=np.rad2deg(np.column_stack([a[f'v{j}'] for j in range(12)]));tails=[];totals=[]
  for k in range(19,len(et),20):
   end=et[k+1] if k+1<len(et) else t[-1];ix=np.flatnonzero((t>=et[k])&(t<end))
   ok=(np.max(abs(p[ix]-np.rad2deg(q[k])),axis=1)<=tol+1e-8)&(np.max(abs(v[ix]),axis=1)<=.5)
   bad=np.flatnonzero(~ok);first=bad[-1]+1 if len(bad) else 0
   if first<len(ix):tails.append((t[ix[first]]-et[k])*1000);totals.append((t[ix[first]]-et[k-19])*1000)
  out[name]=dict(tolerance_deg=tol,settled_blocks=len(tails),tail_ms={k:float(x) for k,x in zip(('median','p95','max'),np.percentile(tails,[50,95,100]))},block_first_to_settled_ms={k:float(x) for k,x in zip(('median','p95','max'),np.percentile(totals,[50,95,100]))},within100ms=int(sum(x<=100 for x in tails)),within150ms=int(sum(x<=150 for x in tails)),within200ms=int(sum(x<=200 for x in tails)))
  print(name,out[name],flush=True)
 Path('joint_tracking/results/endpoint-capture-v1/block_timing.json').write_text(json.dumps(out,indent=2)+'\n')


if __name__=='__main__':main()
