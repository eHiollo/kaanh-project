"""Run vendor controller with all-virtual config and local external interfaces."""
import argparse
import dataclasses
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import socket
import subprocess
import time
import numpy as np
from client import Client, packet
from prepare import ROOT, prepare, validate, sha
from trajectory import build


@dataclasses.dataclass
class Case:
    name: str
    interface: str = 'follower_aj'
    mode: str = 'raw30'
    hz: int = 30
    percent: int = 10
    blocks: int = 1
    disturbance: str = 'none'
    filtered: bool = False
    motor_acc_deg_s2: float = 250
    planner_params: str = ''
    block_pattern: str = 'translated'

    def __post_init__(self):
        if self.mode=='raw30':self.hz=30
        if self.mode in ('repeat60','historical'):self.hz=60
        if self.hz not in (30,60,125,250):raise ValueError('supported input Hz: 30/60/125/250')
        if not 1<=self.percent<=100:raise ValueError('follower percent must be 1..100')
        if not math.isfinite(self.motor_acc_deg_s2) or self.motor_acc_deg_s2<=0:raise ValueError('acceleration must be finite and positive')
        if self.blocks<1:raise ValueError('blocks must be positive')


def wait_until(deadline):
    # CLOCK_MONOTONIC, same clock as the C++ observer. No deadline drift.
    remaining = deadline - time.monotonic()
    if remaining > 0:
        time.sleep(remaining)


def wait_active(c):
    for _ in range(100):
        state=c.state()
        if state['robot_msg']['status']!='Normal':
            raise RuntimeError('controller error during plan start: '+str(state['robot_msg']))
        if state['follower_msg'].get('follower_mode')=='Axis' and state['follower_msg'].get('running_state'):
            return
        time.sleep(.01)
    raise RuntimeError('follower Axis mode not confirmed')


def stop_confirmed(c):
    c.command('stop_follower',False)
    for _ in range(150):
        state=c.state()
        if not state['follower_msg'].get('running_state') and state['robot_msg']['motion']=='Stopped':
            return state
        time.sleep(.02)
    raise RuntimeError('follower stop not confirmed')


def motor_limits(c,acceleration):
    reply=c.command('read_motor --all')['ret_context']
    motors=json.loads(reply) if isinstance(reply,str) else reply
    if not isinstance(motors,list) or len(motors)!=12:raise ValueError('expected 12 motor configurations')
    if all(abs(m['max_acc']-acceleration)<1e-6 and abs(m['min_acc']+acceleration)<1e-6 for m in motors):
        return motors
    stop_confirmed(c)
    c.command('manual_ds')
    for _ in range(150):
        if c.state()['robot_msg']['activate']=='Disabled':break
        time.sleep(.02)
    else:raise RuntimeError('disable not confirmed before test limit change')
    for i,m in enumerate(motors):
        m=dict(m,max_acc=acceleration,min_acc=-acceleration)
        c.command(f'write_motor --id={i} --data='+json.dumps(m,separators=(',',':')))
    reply=c.command('read_motor --all')['ret_context']
    readback=json.loads(reply) if isinstance(reply,str) else reply
    if not all(abs(m['max_acc']-acceleration)<1e-6 and abs(m['min_acc']+acceleration)<1e-6 for m in readback):
        raise RuntimeError('test motor acceleration readback mismatch')
    c.command('manual_en')
    for _ in range(150):
        if c.state()['robot_msg']['activate']=='Enabled':return readback
        time.sleep(.02)
    raise RuntimeError('enable not confirmed after limit change')


def move_initial(c, initial):
    state=c.state()
    current=np.array(state['motion_msg']['motor_pos']).ravel()
    if np.max(np.abs(current-initial))<.008:
        return
    c.command('start_follower')
    c.start_plan('follower_aj --vel_percent=100')
    wait_active(c)
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as setup_socket:
        # Let the existing vendor planner make the transition. A dense setup
        # ramp would itself fill the candidate's queue before the timed test.
        setup_socket.sendto(packet(1,initial),('127.0.0.1',9999))
        for _ in range(500):
            state=c.state();pos=np.array(state['motion_msg']['motor_pos']).ravel()
            if np.max(np.abs(pos-initial))<.008:
                break
            if state['robot_msg']['status']!='Normal':
                raise RuntimeError('initial follower failed: '+str(state['robot_msg']))
            time.sleep(.04)
        else:
            raise RuntimeError('initial pose transition timeout')
    c.command('stop_follower')
    for _ in range(100):
        state=c.state()
        if state['robot_msg']['motion']=='Stopped':
            return
        time.sleep(.02)
    raise RuntimeError('initial follower stop timeout')


class Session:
    def __init__(self, output, timed=False):
        parallel=os.environ.get('JT_PARALLEL_VIRTUAL')=='1'
        offset=10000 if parallel else 0
        if parallel:
            # This mode is entered only by parallel_virtual.py after unshare.
            if os.readlink('/proc/self/ns/net')==os.environ.get('JT_HOST_NETNS'):
                raise RuntimeError('parallel virtual SDK requires a separate network namespace')
            if not os.environ.get('JT_HOST_NETNS'):raise RuntimeError('missing host namespace identity')
        self.output=Path(output).resolve()
        self.output.mkdir(parents=True,exist_ok=False)
        self.runtime=prepare(ROOT/'build/joint-tracking-runs'/(self.output.parent.name+'-'+self.output.name+'-'+hashlib.sha256(str(self.output).encode()).hexdigest()[:8]),port_offset=offset)
        self.port_offset=offset;self.udp_port=10000+offset
        self.ports=validate(self.runtime/'kaanh.xml')
        if timed:
            with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as probe:
                probe.bind(('127.0.0.1',self.udp_port))
            self.ports.append(self.udp_port)
        env=dict(os.environ,JT_OBSERVER_DIR=str(self.output),KAANH_STARTUP_AUTO_LOGIN='1',
                 KAANH_RECORD_DIR=str(self.runtime/'production_record'),
                 LD_PRELOAD=str(ROOT/'build/joint-tracking/libjoint_tracking_observer.so')+':'+
                            str(ROOT/'startup_login/libkaanh_startup_login.so'))
        if timed:
            env['TIMED_AJ_RECORD_DIR']=str(self.output)
            env['TIMED_AJ_BIND_ADDRESS']='127.0.0.1'
            env['TIMED_AJ_UDP_PORT']=str(self.udp_port)
            env['LD_PRELOAD']=str(ROOT/'build/joint-tracking/libtimed_aj_plan.so')+':'+env['LD_PRELOAD']
        if parallel:
            env['JT_VIRTUAL_RT_PRIORITY']='10'
            env['LD_PRELOAD']=str(ROOT/'build/joint-tracking/libvirtual_rt_guard.so')+':'+env['LD_PRELOAD']
        self.log=(self.output/'controller.log').open('w')
        self.process=subprocess.Popen([str(ROOT/'kaanhbin.sdk-2.5.10.6')],cwd=self.runtime,
                                      env=env,stdin=subprocess.PIPE,stdout=self.log,stderr=subprocess.STDOUT)
        self.client=None
        try:
            for _ in range(100):
                if self.process.poll() is not None:
                    raise RuntimeError('controller exited: '+str(self.process.returncode))
                try:
                    self.client=Client(port=5867+offset,plan_port=5888+offset);break
                except OSError:time.sleep(.1)
            if self.client is None:raise RuntimeError('external interface timeout')
            identity=self.client.command('jt_status')
            if identity.get('instance_pid')!=self.process.pid or not identity.get('all_slaves_virtual'):
                self.client.close();self.client=None
                raise RuntimeError('virtual SDK identity mismatch; refusing control commands')
            self.client.command('set_op_mode --manual')
            self.client.command('set_jog_vel --vel_percent=100')
            self.client.command('manual_en')
            # SDK startup gate is separate from action execution timing.
            for _ in range(1500):
                robot=self.client.state()['robot_msg']
                if robot.get('cs_error_code'):raise RuntimeError('virtual SDK startup fault: '+str(robot))
                if robot['activate']=='Enabled':break
                time.sleep(.04)
            else:raise RuntimeError('virtual enable timeout')
        except BaseException:
            self.close();raise

    def close(self):
        if self.client:
            try:self.client.command('stop_follower',False)
            except Exception:pass
            try:self.client.command('jt_finish',False)
            except Exception:pass
            self.client.close()
        try:self.process.wait(timeout=8)
        except subprocess.TimeoutExpired:
            self.process.terminate();self.process.wait(timeout=5)
        self.log.close()
        (self.output/'session.json').write_text(json.dumps(dict(
            controller_returncode=self.process.returncode, commands=self.client.commands if self.client else [],
            runtime=str(self.runtime),ports_checked=self.ports,port_offset=self.port_offset,
            pid=self.process.pid,network_namespace=os.readlink('/proc/self/ns/net')),
            ensure_ascii=False,indent=2)+'\n')


def run(case, output, shared=None):
    output = Path(output).resolve()
    output.mkdir(parents=True, exist_ok=False)
    owned=shared is None
    session=Session(output.parent/(output.name+'-recording')) if owned else shared
    runtime=session.runtime
    ports=session.ports
    shutil.copy2(runtime / 'kaanh.xml', output / 'kaanh.virtual.xml')
    shutil.copy2(runtime / 'manifest.json', output / 'config_manifest.json')
    before = time.monotonic()
    tr = build(case.mode, case.hz, case.blocks, case.block_pattern)
    processing_s = time.monotonic()-before
    np.savez(output / 'trajectory.npz', knots=tr['knots'], q=tr['q'], times=tr['times'],
             positions=tr['positions'], grippers=tr['grippers'], initial=tr['initial'])
    config = dict(case=dataclasses.asdict(case), ports_checked=ports,
                  trajectory_processing_s=processing_s,
                  selected_lookahead_points=tr['lookahead_selected_points'], unselected_points_sent=0,
                  constructed_blocks=tr['constructed'], gripper_io=False, primary_deadline_s=tr['duration']+.033,
                  initial_transition_targets=1,restart_probe_targets=1,
                  duration_s=tr['duration'], source_zip_sha256=sha(ROOT/'joint_tracking/data/model_action_sample.zip'),
                  controller_sha256=sha(ROOT/'kaanhbin.sdk-2.5.10.6'),
                  observer_sha256=sha(ROOT/'build/joint-tracking/libjoint_tracking_observer.so'))
    c=session.client
    command_offset=len(c.commands)
    sock=None
    sent=[]
    config['recording_directory']=str(session.output.relative_to(output.parent))
    try:
        move_initial(c,tr['initial'])
        config['initial_transition_motor_acc_deg_s2']=250
        config['effective_motor_configuration']=motor_limits(c,case.motor_acc_deg_s2)
        shutil.copy2(runtime/'kaanh.xml',output/'kaanh.virtual.xml')
        config['runtime_xml_sha256_at_execution']=sha(output/'kaanh.virtual.xml')
        state=c.state()
        config['initial_state_confirmed'] = state
        c.command('start_follower')
        command = case.interface
        if command == 'follower_aj':
            command += f' --vel_percent={case.percent}'+case.planner_params
        else:
            command += ' --tg=1'
        c.start_plan(command)
        wait_active(c)
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        config['receive_start_count']=c.command('jt_status')['received_count']
        origin = time.monotonic()+.05
        config['origin_monotonic_ns'] = round(origin*1e9)
        seq = 0
        for i, (t, pos) in enumerate(zip(tr['times'], tr['positions'])):
            deadline = origin + float(t)
            if case.disturbance == 'jitter':
                deadline += (i % 4) * .001
            if case.disturbance == 'gap' and .25 <= t < .35:
                continue  # deliberate 100 ms loss, timeline unchanged on recovery
            if case.disturbance=='stop_midway' and t>=.3:
                wait_until(deadline)
                config['interrupted_stop_state']=stop_confirmed(c)
                config['interrupted_stop_ns']=time.monotonic_ns()
                break
            wait_until(deadline)
            seq += 1
            data = packet(seq, pos, case.filtered)
            started = time.monotonic_ns()
            sock.sendto(data, ('127.0.0.1',9999))
            sent.append(dict(seq=seq, scheduled_s=float(t), send_start_ns=started,
                             send_end_ns=time.monotonic_ns(), target_deg=pos.tolist()))
        wait_until(origin+tr['duration'])
        config['packet_window_finished_ns'] = time.monotonic_ns()
        # Drain already sent packets before another test/restart can reuse the
        # process. This wait is measured as execution tail, never subtracted.
        for _ in range(200):
            status=c.command('jt_status')
            if status['received_count']>=config['receive_start_count']+len(sent):break
            time.sleep(.05)
        config['receive_end_count']=status['received_count']
        config['all_packets_processed']=status['received_count']==config['receive_start_count']+len(sent)
        if not config['all_packets_processed']:raise RuntimeError('vendor UDP processing did not drain within 10s')
        wait_until(max(origin+tr['duration']+1.5,time.monotonic()+.3))
        config['main_end_s']=(time.monotonic_ns()-config['origin_monotonic_ns'])*1e-9
        config['before_stop_state'] = c.state()
        stop_confirmed(c)
        time.sleep(.25)
        config['after_stop_state'] = c.state()
        # Restart while holding the last endpoint; no IO and no trajectory jump.
        c.command('start_follower')
        c.start_plan(command)
        wait_active(c)
        restart_pos=tr['q'][-1] if case.disturbance!='stop_midway' else np.array(c.state()['motion_msg']['motor_pos']).ravel()
        restart_rx=c.command('jt_status')['received_count']
        seq += 1
        sock.sendto(packet(seq,restart_pos,case.filtered),('127.0.0.1',9999))
        for _ in range(200):
            if c.command('jt_status')['received_count']>=restart_rx+1:break
            time.sleep(.02)
        stop_confirmed(c)
        time.sleep(.15)
        config['after_restart_state'] = c.state()
        config['analysis_end_s'] = (time.monotonic_ns()-config['origin_monotonic_ns'])*1e-9
        config['run_status'] = 'recorded'
    except Exception as exc:
        config['run_status'] = 'failed'
        config['failure'] = repr(exc)
        try:
            config['failure_stop_state']=stop_confirmed(c)
        except Exception as stop_error:
            config['failure_stop_error']=repr(stop_error)
    finally:
        if sock:
            sock.close()
        config['analysis_end_s'] = (time.monotonic_ns()-config.get('origin_monotonic_ns',time.monotonic_ns()))*1e-9
        config['commands'] = c.commands[command_offset:]
        if owned:
            session.close()
            config['controller_returncode']=session.process.returncode
        (output / 'run.json').write_text(json.dumps(config, ensure_ascii=False, indent=2)+'\n')
        (output / 'sent.jsonl').write_text(''.join(json.dumps(x)+'\n' for x in sent))
    return config


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('output', type=Path)
    p.add_argument('--interface', choices=['follower_aj','follower_aj_tg','follower_aj_direct'],default='follower_aj')
    p.add_argument('--mode',choices=['historical','raw30','repeat60','spline'],default='raw30')
    p.add_argument('--hz',type=int,default=30)
    p.add_argument('--percent',type=int,default=10)
    p.add_argument('--motor-acc',type=float,default=250)
    p.add_argument('--filtered',action='store_true')
    p.add_argument('--blocks',type=int,default=1)
    p.add_argument('--block-pattern',choices=['translated','bounded_sine'],default='translated')
    p.add_argument('--disturbance',choices=['none','jitter','gap','stop_midway'],default='none')
    a=p.parse_args()
    c=Case(a.output.name,a.interface,a.mode,a.hz,a.percent,a.blocks,a.disturbance,a.filtered,a.motor_acc,block_pattern=a.block_pattern)
    result=run(c,a.output)
    print(json.dumps({k:result.get(k) for k in ['run_status','failure','controller_returncode']},ensure_ascii=False))
    raise SystemExit(0 if result['run_status']=='recorded' else 1)
