"""Measure timed_ee on a private virtual SDK; no hardware command connection."""
import json
import math
from pathlib import Path
import subprocess
import time
import numpy as np
from prepare import ROOT,sha
from replay import Session,wait_until
from capture_virtual import wait_plan
from parallel_virtual import virtual_threads
from timed_ee_client import TimedEeClient
from trajectory import JOINTS


def run(output,quick=False):
    output=Path(output);session=None;client=None
    result=dict(kind='isolated virtual SDK timed_ee',real_robot_commands=False,runs=[])
    try:
        session=Session(output,timed=True)
        result['virtual_pid']=session.process.pid;result['threads']=virtual_threads(session.process.pid)
        result['adapter']=session.client.command('jt_status')
        if result['adapter'].get('jt_virtual_bus_requests',0)<1 or result['adapter'].get('jt_virtual_kernel_denials')!=0:raise RuntimeError('virtual bus adapter missing')
        result['init']=wait_plan(session.client,'timed_aj_init --speed=30 --acceleration=100 --jerk=2000',90)
        q=np.load(ROOT/'joint_tracking/data/model_action_sample/actions_full.npy')[:,JOINTS]
        np.savetxt(output/'derived_real30_joint.csv',q,delimiter=',')
        subprocess.run([str(ROOT/'build/joint-tracking/ee_fk'),str(session.runtime/'kaanh.xml'),str(output/'derived_real30_joint.csv'),str(output/'derived_real30_poses.csv')],check=True)
        real_poses=np.loadtxt(output/'derived_real30_poses.csv',delimiter=',').reshape((-1,2,7))

        def replay(name,kind,n,source=None,gap=False,jitter=False,stop=False,invalid=False):
            nonlocal client
            client=TimedEeClient(command_client=session.client,udp_port=session.udp_port)
            started=client.start();base=np.array(started['command_pose_m_quat'])
            record=dict(name=name,source_kind=kind,stream_id=started['stream_id'],started=started,frames=[])
            result['runs'].append(record)
            origin=time.monotonic()+.05;record['scheduled_origin_ns']=round(origin*1e9)
            for i in range(n):
                pose=source[i].copy() if source is not None else base.copy()
                if source is None:
                    phase=2*math.pi*i/(100 if n==1000 else max(1,n-1))
                    pose[0,0]+=.004*math.sin(phase);pose[1,2]+=.003*math.sin(phase)
                    # Quaternion sign flips must not create physical rotations.
                    if i%2:pose[:,3:]*=-1
                if invalid and i==n-1:pose[0,0]=100
                scheduled=i/30+(.25 if gap and i>=20 else 0)+((i%3-1)*.0015 if jitter else 0)
                wait_until(origin+scheduled);sent=time.monotonic_ns()
                if sent*1e-9-origin-scheduled>1/30:raise RuntimeError('sender missed point deadline; no catch-up')
                client.send(pose,final=(i==n-1 and not stop and not invalid))
                record['frames'].append(dict(index=i,scheduled_s=scheduled,send_ns=sent,pose_m_quat=pose.tolist()))
            if invalid:
                for _ in range(250):
                    status=client.status()
                    if not status['active']:break
                    time.sleep(.02)
                else:raise RuntimeError('invalid EE target did not stop')
                if status['reason']!=10:raise RuntimeError('wrong IK rejection reason: '+str(status))
                record['expected_failure']=status
            elif not stop:
                record['finished']=client.wait_finished()
                if record['finished']['received']!=n or record['finished']['consumed']!=n:raise RuntimeError('EE point count mismatch')
            record['stopped']=client.stop()
            if not invalid and record['stopped']['reason'] not in (0,1):raise RuntimeError('unexpected EE stop')
            if gap and record['stopped']['hold_count']<1:raise RuntimeError('block gap did not exercise hold/resume')
            client.close();client=None
        replay('derived_real20','FK of first selected20 real joint prediction points, not native EE model output',20,real_poses[:20])
        wait_plan(session.client,'timed_aj_init --speed=30 --acceleration=100 --jerk=2000',30)
        replay('derived_real30','FK of real joint prediction, not native EE model output',30,real_poses)
        replay('two_blocks','constructed Cartesian translations, unmarked ordinary block boundary',40,gap=True)
        if not quick:replay('long1000_jitter','constructed Cartesian translations with quaternion sign flips and +/-1.5ms send jitter',1000,jitter=True)
        replay('active_stop','constructed translation, active stop before final',10,stop=True)
        replay('restart','constructed new EE stream after active stop',20)
        replay('unreachable','constructed moving Cartesian targets followed by an unreachable target, expected bounded stop',11,invalid=True)
        replay('restart_after_ik_failure','constructed valid new EE stream after IK fault',20)
        result['runtime']=str(session.runtime);result['library_sha256']=sha(ROOT/'build/joint-tracking/libtimed_aj_plan.so');result['source_joint_zip_sha256']=sha(ROOT/'joint_tracking/data/model_action_sample.zip')
        result['passed']=True
    finally:
        if client:client.close()
        if session:
            session.close();result['controller_returncode']=session.process.returncode
        output.mkdir(parents=True,exist_ok=True)
        (output/'ee_virtual.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    if result['controller_returncode']!=0:raise RuntimeError('virtual SDK exit failed')
    print(json.dumps(dict(passed=True,output=str(output),runs=[x['name'] for x in result['runs']]),ensure_ascii=False))
