"""Evaluate residual motion on original recorded arrival times, with explicit tolerances."""
from pathlib import Path
import json,subprocess
import numpy as np
from capture_trial import build_trial


def evaluate(path,et,q):
 a=np.genfromtxt(path,delimiter=',',names=True);t=a['t']
 pos,vel,acc=(np.rad2deg(np.column_stack([a[f'{p}{j}'] for j in range(12)])) for p in ('p','v','a'))
 stop=[];settled={str(x):[] for x in (.1,.3,.5)};missed={str(x):0 for x in (.1,.3,.5)}
 overs=[];backs=[];drifts=[];end_errors=[];tails_by100=0;tails_by150=0;tails_by200=0
 for k in range(19,len(et),20):
  end=et[k+1] if k+1<len(et) else t[-1];ix=np.flatnonzero((t>=et[k])&(t<end));x,v=pos[ix],vel[ix];goal=np.rad2deg(q[k]);slow=np.max(abs(v),axis=1)<=.5
  bad=np.flatnonzero(~slow);first=bad[-1]+1 if len(bad) else 0
  stop.append((t[ix[first]]-et[k])*1000 if first<len(ix) else None)
  for tol in (.1,.3,.5):
   near=slow&(np.max(abs(x-goal),axis=1)<=tol+1e-8);bad=np.flatnonzero(~near);first=bad[-1]+1 if len(bad) else 0
   if first<len(ix):settled[str(tol)].append((t[ix[first]]-et[k])*1000)
   else:missed[str(tol)]+=1
  overs.append(np.max(np.maximum((x-goal)*np.sign(q[k]-q[max(0,k-3)]),0)))
  backs.append(np.max((np.sum(abs(np.diff(x,axis=0)),axis=0)-abs(x[-1]-x[0]))/2))
  drifts.append(np.max(abs(x[min(len(x)-1,np.searchsorted(t[ix],et[k]+.1))]-x[0])))
  end_errors.append(np.max(abs(x[-1]-goal)))
 reference=np.rad2deg(q[np.maximum(0,np.searchsorted(et,t,side='right')-1)])
 finite=[x for x in stop if x is not None]
 result=dict(blocks=135,stopped_before_next=sum(x is not None for x in stop),stopped_within100ms=sum(x is not None and x<=100 for x in stop),stopped_within150ms=sum(x is not None and x<=150 for x in stop),stopped_within200ms=sum(x is not None and x<=200 for x in stop),stop_median_ms_conditional=float(np.median(finite)) if finite else None,stop_p95_ms_conditional=float(np.percentile(finite,95)) if finite else None,stop_max_ms_conditional=float(max(finite)) if finite else None,settle_median_ms_by_tolerance={k:float(np.median(v)) if v else None for k,v in settled.items()},unsettled_by_tolerance=missed,return_p95_deg=float(np.percentile(backs,95)),overshoot_p95_deg=float(np.percentile(overs,95)),drift100_p95_deg=float(np.percentile(drifts,95)),end_error_p95_deg=float(np.percentile(end_errors,95)),end_error_max_deg=float(max(end_errors)),rms_original_deg=float(np.sqrt(np.mean((pos-reference)**2))),jerk_rms=float(np.sqrt(np.mean((np.diff(acc,axis=0)/.004)**2))),max_acc=float(np.max(abs(acc))),max_jerk=float(np.max(abs(np.diff(acc,axis=0)/.004))))
 return result


def main():
 root=build_trial();data=np.load('joint_tracking/results/tail-20261125/replay_input.npz');et,q=data['event_times'],data['positions']
 rows=[]
 for name,path in [('A0',Path('joint_tracking/results/tail-20261125/A0.csv')),('tail35_300_8000',Path('build/tail-design/tail35_A300_J8000.csv'))]:
  if path.is_file():row=evaluate(path,et,q);row['name']=name;rows.append(row);print(json.dumps(row,default=lambda x:x.item()),flush=True)
 for name,ac,j,tol,mode in [('gap225_t01',225,5000,.1,0),('gap225_t03',225,5000,.3,0),('gap300_t03',300,8000,.3,0),('gap450_t03',450,12000,.3,0),('gap450_t05',450,12000,.5,0),('always300_t03',300,8000,.3,1),('always450_t03',450,12000,.3,1),('always450_t05',450,12000,.5,1)]:
  f=root/f'{name}.csv'
  run=subprocess.run([str(root/'replay'),'joint_tracking/results/tail-20261125/input.txt','0',str(f),str(ac),str(j),str(tol),str(mode)],capture_output=True,text=True)
  row=dict(name=name,acceleration_limit=ac,jerk_limit=j,endpoint_tolerance_deg=tol,always_replan=bool(mode),core_log=run.stderr.strip())
  if run.returncode:row.update(failed=True,code=run.returncode)
  else:row.update(evaluate(f,et,q))
  rows.append(row);print(json.dumps(row,default=lambda x:x.item()),flush=True)
 (root/'metrics.json').write_text(json.dumps(rows,indent=2,default=lambda x:x.item())+'\n')


if __name__=='__main__':main()
