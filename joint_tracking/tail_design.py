"""Offline tail-design prototypes only. Never deploys a library or starts a controller."""
from pathlib import Path
import json, subprocess, shutil

def prepare_trial():
    p=Path('build/tail-design');p.mkdir(exist_ok=True)
    core=Path('joint_tracking/timed_core.hpp').read_text()
    assert 'double trial_tail_omega=' not in core
    core=core.replace('    bool ended=false;', '    double trial_tail_omega=35,trial_tail_fade=.020;\n    bool ended=false;')
    core=core.replace('        bool quiet=true,jlimited=false,alimited=false,vlimited=false;', """        double effective_omega=omega;
        if(delay==0&&waiting_for_input&&trial_tail_fade>0){
            const double u=std::clamp(hold_elapsed_s_/trial_tail_fade,0.0,1.0);
            const double mix=u*u*u*(10+u*(-15+6*u));
            ff_scale*=1-mix;
            effective_omega=omega+(trial_tail_omega-omega)*mix;
        }
        bool quiet=true,jlimited=false,alimited=false,vlimited=false;""")
    core=core.replace('omega*omega*omega*(reference[j]-p[j])+3*omega*omega*','effective_omega*effective_omega*effective_omega*(reference[j]-p[j])+3*effective_omega*effective_omega*').replace(')+3*omega*(acceleration_ff',')+3*effective_omega*(acceleration_ff')
    (p/'timed_core.hpp').write_text(core)
    (p/'fixed_a.hpp').write_text(Path('joint_tracking/fixed_a.hpp').read_text())
    for name in ('timed_types.hpp','endpoint_capture.hpp'):shutil.copy2(Path('joint_tracking')/name,p/name)
    source=Path('joint_tracking/tail_replay.cpp').read_text().replace('if(argc!=4)return 2;', 'if(argc!=8)return 2;')
    source=source.replace('fixed_a::apply_motion_limits(l);', 'fixed_a::apply_motion_limits(l);for(unsigned j=0;j<axes;++j){l.amax[j]=std::stod(argv[4])*fixed_a::rad;l.amin[j]=-l.amax[j];l.jerk[j]=std::stod(argv[5])*fixed_a::rad;}')
    source=source.replace('e.delay=std::stod(argv[2]);','e.delay=std::stod(argv[2]);e.trial_tail_omega=std::stod(argv[6]);e.trial_tail_fade=std::stod(argv[7]);')
    (p/'replay.cpp').write_text(source)
    subprocess.run(['c++','-O2','-std=c++17','-I',str(p),str(p/'replay.cpp'),'-o',str(p/'replay')],check=True)
    # Rebuild textual fixture from the independently saved original arrivals.
    import numpy as np
    data=np.load('joint_tracking/results/tail-20261125/replay_input.npz')
    with Path('joint_tracking/results/tail-20261125/input.txt').open('w') as f:
        f.write(f"{len(data['event_times'])} {len(data['cycle_times'])}\n")
        np.savetxt(f,data['initial'][None,:],fmt='%.17g')
        np.savetxt(f,np.column_stack([data['event_times'],data['positions']]),fmt='%.17g')
        np.savetxt(f,data['cycle_times'],fmt='%.17g')

from pathlib import Path
import json,subprocess,numpy as np
prepare_trial();root=Path('build/tail-design');data=np.load('joint_tracking/results/tail-20261125/replay_input.npz');et,ct,q=(data[k] for k in ('event_times','cycle_times','positions'));rows=[]
profiles=[('A0',225,5000,25,0),('limits_only',300,8000,25,0),('fade_only',225,5000,25,.02),('tail35',225,5000,35,.02),('tail30_A300_J8000',300,8000,30,.02),('tail35_A300_J8000',300,8000,35,.02),('tail35_A450_J12000',450,12000,35,.02)]
for name,ac,jerk,w,fade in profiles:
 f=root/f'{name}.csv';subprocess.run([str(root/'replay'),'joint_tracking/results/tail-20261125/input.txt','0',str(f),str(ac),str(jerk),str(w),str(fade)],check=True)
 a=np.genfromtxt(f,delimiter=',',names=True);t=a['t'];pos,vel,acc=(np.rad2deg(np.column_stack([a[f'{p}{j}'] for j in range(12)])) for p in ('p','v','a'))
 over=[];back=[];drift=[];tail=[];unsettled=0;after200=[];speed200=[];endpoint_speeds=[]
 for k in range(19,len(et),20):
  end=et[k+1] if k+1<len(et) else t[-1];ix=np.flatnonzero((t>=et[k])&(t<end));x,v=pos[ix],vel[ix];goal=np.rad2deg(q[k]);near=(np.max(abs(x-goal),axis=1)<=.1)&(np.max(abs(v),axis=1)<=.5);bad=np.flatnonzero(~near);first=bad[-1]+1 if len(bad) else 0
  if first<len(ix):tail.append((t[ix[first]]-et[k])*1000)
  else:unsettled+=1
  over.append(np.max(np.maximum((x-goal)*np.sign(q[k]-q[max(0,k-3)]),0)))
  back.append(np.max((np.sum(abs(np.diff(x,axis=0)),axis=0)-abs(x[-1]-x[0]))/2))
  drift.append(np.max(abs(x[min(len(x)-1,np.searchsorted(t[ix],et[k]+.1))]-x[0])))
  j=min(len(x)-1,np.searchsorted(t[ix],et[k]+.2));after200.append(np.max(abs(x[j]-goal)));speed200.append(np.max(abs(v[j])));endpoint_speeds.append(np.max(abs(v[0])))
 reference=np.rad2deg(q[np.maximum(0,np.searchsorted(et,t,side='right')-1)])
 row=dict(name=name,acceleration_limit=ac,jerk_limit=jerk,tail_omega=w,tail_ff_fade_s=fade,unsettled_blocks=unsettled,settle_median_ms_conditional=float(np.median(tail)),return_p95_deg=float(np.percentile(back,95)),overshoot_p95_deg=float(np.percentile(over,95)),drift100_p95_deg=float(np.percentile(drift,95)),error200_p95_deg=float(np.percentile(after200,95)),speed200_p95_deg_s=float(np.percentile(speed200,95)),endpoint_speed_p50_deg_s=float(np.median(endpoint_speeds)),endpoint_speed_p95_deg_s=float(np.percentile(endpoint_speeds,95)),rms_original_deg=float(np.sqrt(np.mean((pos-reference)**2))),jerk_rms=float(np.sqrt(np.mean((np.diff(acc,axis=0)/.004)**2))),max_acc=float(np.max(abs(acc))),max_jerk=float(np.max(abs(np.diff(acc,axis=0)/.004))))
 rows.append(row);print(json.dumps(row),flush=True)
(root/'metrics.json').write_text(json.dumps(rows,indent=2)+'\n')
