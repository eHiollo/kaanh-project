"""Replay one target per model tick into the virtual-only custom Plan."""
import argparse
import json
from pathlib import Path
import socket
import shutil
import time

import numpy as np
from prepare import ROOT, sha
from replay import Session, move_initial, motor_limits, wait_until
from trajectory import build
from timed_client import encode_target


def stop(c):
    c.command('taj_stop')
    for _ in range(250):
        s=c.command('taj_status')
        if not s['active'] and c.state()['robot_msg']['motion']=='Stopped':
            return s
        time.sleep(.02)
    raise RuntimeError('custom Plan stop not confirmed within 5s')


def run(output, blocks=1, block_pattern='translated', disturbance='none', delay=.04, omega=30, jerk=5000, acceleration=250,motion='sample',omit_final=False,lookahead=1,velocity_ff=0,acceleration_ff=0,velocity_bandwidth_hz=0,terminal_ff_time_s=0,startup_ff_time_s=0):
    output=Path(output).resolve();output.mkdir(parents=True,exist_ok=False)
    tr=build('raw30',30,blocks,block_pattern)
    if motion=='hold':
        tr['q'][:]=tr['initial'];tr['positions'][:]=tr['initial']
    np.savez(output/'trajectory.npz',knots=tr['knots'],q=tr['q'],initial=tr['initial'])
    config=dict(blocks=blocks,block_pattern=block_pattern,constructed=blocks>1 or motion!='sample',motion=motion,omit_final=omit_final,
                input_dt_s=1/30,delay_s=delay,lookahead=lookahead,derivative_method='backward' if lookahead==1 else 'centered',omega=omega,jerk_deg_s3=jerk,
                velocity_ff=velocity_ff,acceleration_ff=acceleration_ff,velocity_bandwidth_hz=velocity_bandwidth_hz,terminal_ff_time_s=terminal_ff_time_s,startup_ff_time_s=startup_ff_time_s,motor_acc_deg_s2=acceleration,disturbance=disturbance,duration_s=tr['duration'],
                source_zip_sha256=sha(ROOT/'joint_tracking/data/model_action_sample.zip'),
                controller_sha256=sha(ROOT/'kaanhbin.sdk-2.5.10.6'),
                plan_sha256=sha(ROOT/'build/joint-tracking/libtimed_aj_plan.so'),
                single_send=True,unselected_points_sent=0,gripper_io=False)
    session=None;sent=[]
    try:
        session=Session(output.parent/(output.name+'-recording'),timed=True)
        c=session.client
        config['recording_directory']=session.output.name
        config['ports_checked']=session.ports
        move_initial(c,tr['initial'])
        config['effective_motor_configuration']=motor_limits(c,acceleration)
        config['initial_state']=c.state()
        c.start_plan(f'timed_aj --stream_id=1 --delay={delay} --omega={omega} --jerk={jerk} --lookahead={lookahead} --velocity_ff={velocity_ff} --acceleration_ff={acceleration_ff} --velocity_bandwidth={velocity_bandwidth_hz} --terminal_ff_time={terminal_ff_time_s} --startup_ff_time={startup_ff_time_s}')
        for _ in range(200):
            if c.command('taj_status')['ready']:break
            time.sleep(.01)
        else:raise RuntimeError('custom Plan did not start')
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
            origin=time.monotonic()+.05;config['origin_monotonic_ns']=round(origin*1e9)
            for i,(t,q) in enumerate(zip(tr['times'],tr['positions'])):
                if disturbance=='gap' and .25<=t<.35:continue
                deadline=origin+float(t)+(i%4*.001 if disturbance=='jitter' else 0)
                wait_until(deadline)
                if disturbance=='stop_midway' and t>=.3:
                    config['midway_stop_ns']=time.monotonic_ns();config['midway_stop']=stop(c);break
                packet=encode_target(1,i,np.deg2rad(q),i==len(tr['times'])-1 and not omit_final)
                begin=time.monotonic_ns();sock.sendto(packet,('127.0.0.1',10000))
                sent.append(dict(index=i,scheduled_s=float(t),send_start_ns=begin,
                                 send_end_ns=time.monotonic_ns(),target_deg=q.tolist()))
            config['last_send_ns']=time.monotonic_ns()
            wait_until(origin+tr['duration']+1)
            config['before_stop']=c.command('taj_status')
            config['robot_before_stop']=c.state()
            config['stop_request_ns']=time.monotonic_ns();config['after_stop']=stop(c)
            config['stop_confirmed_ns']=time.monotonic_ns()
            # A fresh stream must reject a simulated stale datagram; only one
            # new target is sent for the restart hold.
            c.start_plan(f'timed_aj --stream_id=2 --delay={delay} --omega={omega} --jerk={jerk} --lookahead={lookahead} --velocity_ff={velocity_ff} --acceleration_ff={acceleration_ff} --velocity_bandwidth={velocity_bandwidth_hz} --terminal_ff_time={terminal_ff_time_s} --startup_ff_time={startup_ff_time_s}')
            for _ in range(200):
                if c.command('taj_status')['ready']:break
                time.sleep(.01)
            else:raise RuntimeError('custom Plan restart did not start')
            hold=np.array(c.state()['motion_msg']['motor_pos']).ravel()
            sock.sendto(json.dumps(dict(stream_id=0,index=0,position_rad=[0]*12,final=True)).encode(),('127.0.0.1',10000))
            sock.sendto(encode_target(2,0,np.deg2rad(hold),True),('127.0.0.1',10000))
            time.sleep(.35)
            config['restart_before_stop']=c.command('taj_status')
            config['restart_after_stop']=stop(c)
        config['run_status']='recorded'
    except Exception as error:
        config['run_status']='failed';config['failure']=repr(error)
        if session:
            try:config['failure_stop']=stop(session.client)
            except Exception as stop_error:config['failure_stop_error']=repr(stop_error)
    finally:
        if session:
            config['commands']=session.client.commands
            session.close();config['controller_returncode']=session.process.returncode
            for source,target in [('kaanh.xml','kaanh.virtual.xml'),('ethercat.xml','ethercat.virtual.xml'),('manifest.json','config_manifest.json')]:
                shutil.copy2(session.runtime/source,output/target)
        (output/'run.json').write_text(json.dumps(config,ensure_ascii=False,indent=2)+'\n')
        (output/'sent.jsonl').write_text(''.join(json.dumps(x)+'\n' for x in sent))
    return config


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('output',type=Path)
    p.add_argument('--blocks',type=int,default=1);p.add_argument('--block-pattern',choices=['translated','bounded_sine'],default='translated')
    p.add_argument('--disturbance',choices=['none','jitter','gap','stop_midway'],default='none')
    p.add_argument('--delay',type=float,default=.04);p.add_argument('--omega',type=float,default=30)
    p.add_argument('--jerk',type=float,default=5000);p.add_argument('--motor-acc',type=float,default=250)
    p.add_argument('--motion',choices=['sample','hold'],default='sample');p.add_argument('--omit-final',action='store_true')
    p.add_argument('--lookahead',type=int,choices=[1,2],default=1)
    p.add_argument('--velocity-ff',type=float,default=0);p.add_argument('--acceleration-ff',type=float,default=0)
    p.add_argument('--velocity-bandwidth',type=float,default=0)
    p.add_argument('--terminal-ff-time',type=float,default=0)
    p.add_argument('--startup-ff-time',type=float,default=0)
    a=p.parse_args();result=run(a.output,a.blocks,a.block_pattern,a.disturbance,a.delay,a.omega,a.jerk,a.motor_acc,a.motion,a.omit_final,a.lookahead,a.velocity_ff,a.acceleration_ff,a.velocity_bandwidth,a.terminal_ff_time,a.startup_ff_time)
    print(json.dumps({k:result.get(k) for k in ('run_status','failure','before_stop','after_stop','restart_before_stop','controller_returncode')},ensure_ascii=False),flush=True)
    raise SystemExit(0 if result['run_status']=='recorded' else 1)
