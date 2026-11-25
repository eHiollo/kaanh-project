"""Exercise the public client against a fresh virtual SDK, including finish()."""
import argparse
import json
from pathlib import Path
import time
import shutil
import numpy as np
from replay import Session,move_initial,wait_until
from timed_client import TimedJointClient
from trajectory import build
from prepare import ROOT,sha


def run(root):
    root=Path(root).resolve();root.mkdir(parents=True,exist_ok=True)
    session=Session(root/'client-api-recording',timed=True)
    client=None;result=dict(verified=False,source_zip_sha256=sha(ROOT/'joint_tracking/data/model_action_sample.zip'),
        plan_sha256=sha(ROOT/'build/joint-tracking/libtimed_aj_plan.so'),recording_directory='client-api-recording')
    try:
        tr=build();move_initial(session.client,tr['initial'])
        client=TimedJointClient(session.client);result['started']=client.start()
        origin=time.monotonic()+.05;result['origin_monotonic_ns']=round(origin*1e9)
        frames=[]
        for i,q in enumerate(tr['q']):
            wait_until(origin+i/30);begin=time.monotonic_ns()
            index=client.send(np.deg2rad(q),final=i==len(tr['q'])-1)
            frames.append(dict(index=index,send_start_ns=begin))
        result['finished']=client.wait_finished();result['finished_s']=time.monotonic()-origin
        result['stopped']=client.stop();result['robot']=client.commands.state()['robot_msg']
        result['frames']=frames
        assert [x['index'] for x in frames]==list(range(20))
        assert result['finished']['received']==result['finished']['consumed']==20
        assert result['started']['ready'] and not result['stopped']['active']
        assert result['robot']['motion']=='Stopped' and result['robot']['cs_error_code']==0
        result['verified']=True
    except Exception as error:
        result['failure']=repr(error)
    finally:
        if client:
            try:client.close()
            except Exception as error:result['close_failure']=repr(error);result['verified']=False
        session.close();result['controller_returncode']=session.process.returncode
        for source,target in [('kaanh.xml','kaanh.virtual.xml'),('ethercat.xml','ethercat.virtual.xml'),('manifest.json','config_manifest.json')]:
            shutil.copy2(session.runtime/source,session.output/target)
        assert session.process.returncode==0
        (root/'client_api_smoke.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('results',type=Path);a=p.parse_args()
    result=run(a.results);print(json.dumps(result,ensure_ascii=False,indent=2));raise SystemExit(0 if result['verified'] else 1)
