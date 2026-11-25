"""Fresh virtual SDK instance per custom Plan case; no concurrent analysis load."""
import argparse
import json
from pathlib import Path
from timed_replay import run
from timed_analyze import analyze

def cases():
    return [
        ('timed_raw30',{}),
        ('timed_blocks3',dict(blocks=3)),
        ('timed_bounded10',dict(blocks=10,block_pattern='bounded_sine')),
        ('timed_bounded50',dict(blocks=50,block_pattern='bounded_sine')),
        ('timed_jitter',dict(disturbance='jitter')),
        ('timed_gap',dict(disturbance='gap')),
        ('timed_stop',dict(disturbance='stop_midway')),
        ('timed_hold',dict(motion='hold')),
        ('timed_unmarked_end',dict(omit_final=True)),
    ]

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('output',type=Path);p.add_argument('--only',nargs='*');p.add_argument('--resume',action='store_true')
    p.add_argument('--delay',type=float,default=.04);p.add_argument('--lookahead',type=int,choices=[1,2],default=1)
    p.add_argument('--omega',type=float,default=30);p.add_argument('--jerk',type=float,default=5000)
    p.add_argument('--velocity-ff',type=float,default=0);p.add_argument('--acceleration-ff',type=float,default=0);p.add_argument('--velocity-bandwidth',type=float,default=0);p.add_argument('--terminal-ff-time',type=float,default=0);p.add_argument('--startup-ff-time',type=float,default=0);a=p.parse_args()
    root=a.output.resolve();root.mkdir(parents=True,exist_ok=a.resume)
    for name,options in cases():
        if a.only and name not in a.only:continue
        if a.resume and (root/name/'run.json').exists():
            previous=json.loads((root/name/'run.json').read_text())
            if any(abs(previous.get(key,default)-value)>1e-12 for key,default,value in [
                ('delay_s',.1,a.delay),('lookahead',2,a.lookahead),('omega',35,a.omega),('jerk_deg_s3',5000,a.jerk),
                ('velocity_ff',1,a.velocity_ff),('acceleration_ff',1,a.acceleration_ff),('velocity_bandwidth_hz',0,a.velocity_bandwidth),('terminal_ff_time_s',0,a.terminal_ff_time),('startup_ff_time_s',0,a.startup_ff_time)]):
                raise RuntimeError(name+' resume parameters differ from the saved run')
            existing=analyze(root/name,plot=not (root/name/'tracking.png').exists())
            if not existing['verified']:raise RuntimeError(name+' existing validation failed')
            print('VERIFIED EXISTING '+name,flush=True);continue
        print('RUN '+name,flush=True)
        result=run(root/name,delay=a.delay,lookahead=a.lookahead,omega=a.omega,jerk=a.jerk,velocity_ff=a.velocity_ff,acceleration_ff=a.acceleration_ff,velocity_bandwidth_hz=a.velocity_bandwidth,terminal_ff_time_s=a.terminal_ff_time,startup_ff_time_s=a.startup_ff_time,**options)
        print(json.dumps(dict(name=name,status=result['run_status'],failure=result.get('failure')),ensure_ascii=False),flush=True)
        if result['run_status']!='recorded':raise RuntimeError(name+' replay failed')
        metrics=analyze(root/name)
        print(json.dumps(dict(name=name,verified=metrics['verified'],completion=metrics['completion']['0.1'],transport=metrics['transport'],cost_us=metrics['execution_cost_us']),ensure_ascii=False),flush=True)
        if not metrics['verified']:raise RuntimeError(name+' validation failed')
