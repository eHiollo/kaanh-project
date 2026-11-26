"""Run built-in endpoint-capture presets on an isolated all-virtual SDK only."""
import argparse
import json
from pathlib import Path
import time
from replay import Session


def wait_plan(client,command,timeout):
    status_command='tee_status' if command.split()[0]=='timed_ee_test' else 'taj_status'
    previous=client.command(status_command)['stream_id']
    client.start_plan(command)
    deadline=time.monotonic()+timeout
    seen=False
    while time.monotonic()<deadline:
        status=client.command(status_command)
        if status['stream_id']>previous:
            seen=True
            if not status['active']:
                completed=status.get('last_execution',status)
                if completed['reason']:raise RuntimeError('virtual plan failed: '+str(completed))
                return completed
        time.sleep(.02)
    raise TimeoutError(f'virtual Plan timeout: {command}, seen={seen}')


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    output=args.output.resolve()
    session=None
    result=dict(kind='all-virtual SDK built-in full30 comparison',real_robot_commands=False)
    try:
        session=Session(output,timed=True)
        status=session.client.command('taj_status')
        if status['feedback_source']!='virtual' or not all(status['virtual_axes']):
            raise RuntimeError('refuse motion unless all twelve axes are virtual')
        result['initial_status']=status
        result['runs']=[]
        for preset in ('A','capture_hold','capture_direct','capture_fast'):
            init=wait_plan(session.client,'timed_aj_init --speed=5 --acceleration=25 --jerk=500',90)
            run=wait_plan(session.client,'timed_aj_test --preset='+preset,10)
            result['runs'].append(dict(preset=preset,init=init,status=run))
        result['status']='completed'
    except Exception as ex:
        result.update(status='failed_before_or_during_virtual_test',reason=repr(ex))
        raise
    finally:
        if session:
            try:
                session.client.command('taj_stop')
                for _ in range(250):
                    if not session.client.command('taj_status')['active']:break
                    time.sleep(.02)
            finally:session.close()
        output.mkdir(parents=True,exist_ok=True)
        (output/'capture_virtual.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')


if __name__=='__main__':main()
