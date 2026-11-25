"""Compare endpoint bands on identical recorded targets and control clocks."""
from pathlib import Path
import json,subprocess
import numpy as np
from scipy.spatial.transform import Rotation
from ee_analyze import fk
from prepare import ROOT


def run(source,output):
 source=Path(source);output=Path(output);output.mkdir(parents=True,exist_ok=True)
 exe=output/'ee_tail_replay';subprocess.run(['c++','-O2','-std=c++17','-I',str(ROOT/'joint_tracking'),str(ROOT/'joint_tracking/ee_tail_replay.cpp'),'-o',str(exe)],check=True)
 data=json.loads((source/'ee_virtual.json').read_text());results=[]
 for record in data['runs']:
  if record['name'] not in ('derived_real30','two_blocks','long1000_jitter','restart'):continue
  prefix='stream_'+str(record['stream_id'])
  event=np.genfromtxt(source/(prefix+'_events.csv'),delimiter=',',names=True,ndmin=1)
  cycles=np.genfromtxt(source/(prefix+'_cycles.csv'),delimiter=',',names=True,ndmin=1)
  origin=event['monotonic_ns'][0];times=(cycles['monotonic_ns']-origin)*1e-9
  available=(event['end_ns']-origin)*1e-9;received=(event['monotonic_ns']-origin)*1e-9
  points=np.stack([event['pos'+str(j)] for j in range(12)],axis=1)
  final=np.zeros(len(event));final[-1]=1
  input_file=output/(record['name']+'_input.txt')
  with input_file.open('w') as f:
   f.write(f'{len(event)} {len(times)}\n'+' '.join(map(str,record['started']['command_joint_rad']))+'\n')
   np.savetxt(f,np.c_[received,available,final,points]);np.savetxt(f,times)
  goal=np.array(record['frames'][-1]['pose_m_quat'])
  for band in (0,.025,.05,.075,.1,.15,.2,.3,.5):
   path=output/(record['name']+f'_band{band}.csv');subprocess.run([str(exe),str(input_file),str(band),str(path)],check=True)
   replay=np.genfromtxt(path,delimiter=',',names=True);q=np.stack([replay['p'+str(j)] for j in range(12)],axis=1)
   v=np.stack([replay['v'+str(j)] for j in range(12)],axis=1);a=np.stack([replay['a'+str(j)] for j in range(12)],axis=1)
   endpoint=fk(q[-1:],Path(data['runtime'])/'kaanh.xml',output,record['name']+f'_band{band}_end')[0]
   pos=np.linalg.norm(endpoint[:,:3]-goal[:,:3],axis=1)*1000
   angle=(Rotation.from_quat(goal[:,3:]).inv()*Rotation.from_quat(endpoint[:,3:])).magnitude()*180/np.pi
   good=(np.max(np.abs(v),axis=1)<=np.deg2rad(.5))&(replay['t']>=received[-1]);hit=np.flatnonzero(np.logical_and.accumulate(good[::-1])[::-1])
   result=dict(name=record['name'],joint_band_deg=band,tail_ms=float((replay['t'][hit[0]]-received[-1])*1000) if len(hit) else None,end_position_mm=pos.tolist(),end_orientation_deg=angle.tolist())
   if band==0:
    baseline=np.stack([cycles['target'+str(j)] for j in range(12)],axis=1);result['native_parity_max_rad']=float(np.max(np.abs(q-baseline)))
   results.append(result)
 (output/'comparison.json').write_text(json.dumps(results,indent=2)+'\n')
 for r in results:print(r)

if __name__=='__main__':
 import sys;run(sys.argv[1],sys.argv[2])
