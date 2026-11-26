"""Run an all-virtual SDK next to hardware without sharing its network stack."""
import argparse
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time
from prepare import ROOT, sha


def hardware_snapshot():
    """Read procfs only: never open a hardware command or UDP connection."""
    result=[]
    for proc in Path('/proc').iterdir():
        if not proc.name.isdigit():continue
        try:
            if (proc/'exe').resolve()!=ROOT/'kaanhbin.sdk-2.5.10.6':continue
            threads=[]
            for task in (proc/'task').iterdir():
                tid=int(task.name);policy=os.sched_getscheduler(tid)
                if policy not in (os.SCHED_FIFO,os.SCHED_RR):continue
                threads.append(dict(tid=tid,policy=policy,priority=os.sched_getparam(tid).sched_priority,
                                    cpus=sorted(os.sched_getaffinity(tid)),
                                    schedstat=[int(x) for x in (task/'schedstat').read_text().split()]))
            result.append(dict(pid=int(proc.name),cwd=str((proc/'cwd').resolve()),
                               network_namespace=os.readlink(proc/'ns/net'),threads=threads))
        except (FileNotFoundError,ProcessLookupError):continue
    return result


def virtual_threads(pid):
    result=[]
    for task in Path(f'/proc/{pid}/task').iterdir():
        tid=int(task.name)
        result.append(dict(tid=tid,policy=os.sched_getscheduler(tid),
                           priority=os.sched_getparam(tid).sched_priority,
                           cpus=sorted(os.sched_getaffinity(tid))))
    if not result or any(t['priority']>10 or t['cpus']!=[int(os.environ['JT_VIRTUAL_CPU'])] for t in result):
        raise RuntimeError('virtual CPU/priority isolation verification failed')
    return result


def smoke(output):
    from replay import Session, wait_until
    from timed_client import TimedJointClient
    import numpy as np
    session=None;client=None
    result=dict(kind='constructed 20-point production UDP smoke',real_robot_commands=False)
    try:
        session=Session(output,timed=True)
        status=session.client.command('taj_status')
        if status['feedback_source']!='virtual' or not all(status['virtual_axes']):raise RuntimeError('nonvirtual feedback')
        result['bus_adapter']=session.client.command('jt_status')
        if result['bus_adapter'].get('jt_virtual_bus_requests',0)<1 or result['bus_adapter'].get('jt_virtual_kernel_denials')!=0:raise RuntimeError('virtual bus adapter was bypassed')
        result['virtual_pid']=session.process.pid;result['threads']=virtual_threads(session.process.pid)
        result['network_namespace']=os.readlink(f'/proc/{session.process.pid}/ns/net')
        result['device_handles']=[os.readlink(fd) for fd in Path(f'/proc/{session.process.pid}/fd').iterdir() if os.readlink(fd).startswith('/dev/')]
        if any('EtherCAT' in x or 'tty' in x for x in result['device_handles']):raise RuntimeError('unexpected hardware device handle')
        result['runtime']=str(session.runtime)
        q=np.deg2rad(np.array(session.client.state()['motion_msg']['motor_pos']).ravel())
        if q.shape!=(12,):raise RuntimeError('unexpected virtual axis count')
        client=TimedJointClient(command_client=session.client,host='127.0.0.1',udp_port=session.udp_port)
        result['started']=client.start()
        if result['started']['tracking_profile']!='capture_fast':raise RuntimeError('wrong production profile')
        origin=time.monotonic()+.05;frames=[]
        for i in range(20):
            target=q.copy();target[0]+=math.radians(.2)*math.sin(2*math.pi*i/19)
            wait_until(origin+i/30)
            sent=time.monotonic_ns();client.send(target,final=i==19)
            frames.append(dict(index=i,send_ns=sent,position_rad=target.tolist()))
        result['finished']=client.wait_finished(timeout_s=5)
        result['stopped']=client.stop();result['frames']=frames
        if result['finished']['received']!=20 or result['finished']['consumed']!=20:raise RuntimeError('not all twenty points consumed')
        if result['finished']['reason'] or result['finished']['rejected']:raise RuntimeError('virtual tracking fault')
        result['passed']=True
    finally:
        if client:client.close()
        if session:
            session.close();result['controller_returncode']=session.process.returncode
        output.mkdir(parents=True,exist_ok=True)
        (output/'parallel_smoke.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    if result['controller_returncode']!=0:raise RuntimeError('virtual SDK did not exit normally')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('output',type=Path)
    p.add_argument('--suite',choices=('smoke','capture','ee','ee_quick','ee_builtin'),default='smoke')
    p.add_argument('--cpu',type=int,help='virtual CPU, default highest permitted CPU')
    p.add_argument('--inside',action='store_true',help=argparse.SUPPRESS)
    args=p.parse_args();output=args.output.resolve()
    if args.inside:
        if os.readlink('/proc/self/ns/net')==os.environ.get('JT_HOST_NETNS'):raise RuntimeError('network namespace not isolated')
        subprocess.run(['ip','link','set','lo','up'],check=True)
        links=json.loads(subprocess.check_output(['ip','-j','link','show'],text=True))
        if sorted(x['ifname'] for x in links)!=['lo']:raise RuntimeError('unexpected external network interface')
        if args.suite=='smoke':smoke(output/'sdk')
        elif args.suite=='ee_builtin':
            from ee_builtin_virtual import run
            run(output/'sdk')
        elif args.suite in ('ee','ee_quick'):
            from ee_virtual import run
            run(output/'sdk',quick=args.suite=='ee_quick')
        else:
            # The same full30 comparison runner, now using remapped Session.
            subprocess.run([sys.executable,str(ROOT/'joint_tracking/capture_virtual.py'),str(output/'sdk')],check=True)
        return
    if os.geteuid()!=0:raise RuntimeError('run with sudo: network namespace and SDK require it')
    if output.exists():raise FileExistsError('use a fresh output directory')
    output.mkdir(parents=True)
    before=hardware_snapshot();xml_hash=sha(ROOT/'kaanh.xml')
    allowed=os.sched_getaffinity(0)
    busy={cpu for proc in before for thread in proc['threads'] for cpu in thread['cpus']}
    preferred=allowed-busy
    cpu=args.cpu if args.cpu is not None else max(preferred or allowed)
    if cpu not in allowed:raise ValueError('virtual CPU unavailable')
    if len(allowed)<2:raise RuntimeError('parallel SDK requires at least two available CPUs')
    guard=ROOT/'build/joint-tracking/libvirtual_rt_guard.so'
    if not guard.is_file():raise FileNotFoundError('build joint_tracking CMake targets first')
    host_ns=os.readlink('/proc/self/ns/net')
    env=dict(os.environ,JT_PARALLEL_VIRTUAL='1',JT_HOST_NETNS=host_ns,JT_VIRTUAL_CPU=str(cpu))
    # Set affinity/nice on our child only. Never alter the hardware process.
    command=['taskset','-c',str(cpu),'nice','-n','10','unshare','--net',
             sys.executable,str(Path(__file__).resolve()),str(output),'--suite',args.suite,'--inside']
    result=dict(host_network_namespace=host_ns,hardware_before=before,virtual_cpu=cpu,
                port_offset=10000,xml_sha256_before=xml_hash,command=command)
    result['host_listeners_before']=subprocess.check_output(['ss','-lntup'],text=True)
    try:
        completed=subprocess.run(command,env=env)
        result['returncode']=completed.returncode
    finally:
        result['hardware_after']=hardware_snapshot();result['xml_sha256_after']=sha(ROOT/'kaanh.xml')
        result['host_listeners_after']=subprocess.check_output(['ss','-lntup'],text=True)
        result['hardware_pids_unchanged']={x['pid'] for x in before}=={x['pid'] for x in result['hardware_after']}
        def rt_settings(snapshot):
            return {x['pid']:(x['network_namespace'],[(t['tid'],t['policy'],t['priority'],t['cpus']) for t in x['threads']]) for x in snapshot}
        result['hardware_rt_settings_unchanged']=rt_settings(before)==rt_settings(result['hardware_after'])
        (output/'isolation.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    if result['returncode']!=0:raise RuntimeError('virtual test failed; inspect output/controller logs')
    if not result['hardware_pids_unchanged'] or not result['hardware_rt_settings_unchanged'] or xml_hash!=result['xml_sha256_after']:raise RuntimeError('host isolation check failed')
    print(json.dumps(dict(passed=True,output=str(output),hardware_pids=[x['pid'] for x in before],
                         virtual_command_port=15867,virtual_udp_port=20000,network='private loopback only'),ensure_ascii=False))


if __name__=='__main__':main()
