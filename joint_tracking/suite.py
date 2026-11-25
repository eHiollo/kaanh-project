"""Each case starts a fresh all-virtual vendor instance to isolate TG history."""
import argparse
import json
from pathlib import Path
import time
from replay import Case, run
from analyze import analyze


def cases():
    yield Case('absolute_historical_p10',mode='historical',hz=60)
    yield Case('absolute_raw30_p10')
    yield Case('absolute_repeat60_p10',mode='repeat60',hz=60)
    # Original source operator used 12%; compare it explicitly with deployed 10%.
    yield Case('absolute_repeat60_p12',mode='repeat60',hz=60,percent=12)
    yield Case('absolute_raw30_p100',percent=100)
    for hz in (60,125,250):
        yield Case(f'absolute_spline{hz}_p100',mode='spline',hz=hz,percent=100)
    yield Case('tg_raw30_unfiltered',interface='follower_aj_tg')
    yield Case('tg_raw30_filtered',interface='follower_aj_tg',filtered=True)
    yield Case('tg_raw30_blocks3',interface='follower_aj_tg',blocks=3)
    yield Case('tg_raw30_bounded_blocks10',interface='follower_aj_tg',blocks=10,block_pattern='bounded_sine')
    for hz in (60,125,250):
        yield Case(f'tg_spline{hz}_filtered',interface='follower_aj_tg',mode='spline',hz=hz,filtered=True)
    yield Case('direct_raw30',interface='follower_aj_direct')
    for hz in (60,125,250):
        yield Case(f'direct_spline{hz}',interface='follower_aj_direct',mode='spline',hz=hz)
    yield Case('absolute_raw30_acc1000',percent=100,motor_acc_deg_s2=1000)
    yield Case('absolute_raw30_acc2500',percent=100,motor_acc_deg_s2=2500)
    yield Case('absolute_raw30_acc2500_after_init',percent=100,motor_acc_deg_s2=2500)
    yield Case('absolute_repeat60_p100',mode='repeat60',hz=60,percent=100)
    yield Case('absolute_repeat60_p100_acc1000',mode='repeat60',hz=60,percent=100,motor_acc_deg_s2=1000)
    yield Case('absolute_repeat60_p100_blocks3',mode='repeat60',hz=60,percent=100,blocks=3)
    yield Case('absolute_repeat60_p100_gap',mode='repeat60',hz=60,percent=100,disturbance='gap')
    yield Case('absolute_repeat60_p100_jitter',mode='repeat60',hz=60,percent=100,disturbance='jitter')
    yield Case('absolute_raw30_params40',percent=100,planner_params=' --max_vel=3 --max_acc=40 --max_dec=40 --max_jerk=100')
    for disturbance in ('jitter','gap','stop_midway'):
        yield Case(f'absolute_raw30_{disturbance}',percent=100,disturbance=disturbance)
    yield Case('absolute_raw30_blocks3',percent=100,blocks=3)
    yield Case('absolute_raw30_bounded_blocks10',percent=100,blocks=10,block_pattern='bounded_sine')
    for interface in ('follower_aj_direct',):
        short='absolute' if interface=='follower_aj' else 'direct'
        for disturbance in ('jitter','gap','stop_midway'):
            yield Case(f'{short}_spline250_{disturbance}',interface=interface,mode='spline',hz=250,
                       percent=100,disturbance=disturbance)
        yield Case(f'{short}_spline250_blocks3',interface=interface,mode='spline',hz=250,percent=100,blocks=3)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('output',type=Path);p.add_argument('--only',nargs='*')
    p.add_argument('--include-historical-controls',action='store_true',
                   help='显式启用旧的重复发送对照；不属于单次发送候选')
    a=p.parse_args();root=a.output.resolve();root.mkdir(parents=True,exist_ok=False)
    for case in cases():
        if a.only and case.name not in a.only:continue
        if case.mode in ('historical','repeat60') and not a.include_historical_controls:continue
        print('RUN '+case.name,flush=True)
        result=run(case,root/case.name)
        print(json.dumps(dict(name=case.name,status=result['run_status'],failure=result.get('failure')),ensure_ascii=False),flush=True)
        try:
            metrics=analyze(root/case.name)
            print(json.dumps(dict(name=case.name,status=metrics['run_status'],
                completion=metrics.get('completion'),deadline_error=metrics.get('endpoint_error_at_deadline_deg')),ensure_ascii=False),flush=True)
        except Exception as error:
            (root/case.name/'analysis_error.txt').write_text(repr(error)+'\n')
            print('ANALYSIS FAILED '+repr(error),flush=True)
