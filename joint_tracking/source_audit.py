"""Rebuild historical scheduling evidence from the supplied portable sample."""
import hashlib
import json
from pathlib import Path
import numpy as np
from prepare import DATA,ROOT
from trajectory import load


def audit():
    actions,initial,events=load()
    sent=[x for x in events if x['event']=='sent']
    get=lambda name:next(x for x in events if x['event']==name)
    start=get('execution_start')['started_s']
    scheduled=np.array([x['scheduled_s'] for x in sent])
    wire=np.array([x['udp_send_started_s'] for x in sent])
    lag=wire-scheduled
    result=dict(source_zip_sha256=hashlib.sha256((DATA.parent/'model_action_sample.zip').read_bytes()).hexdigest(),
                model_hz=30,selected_points=20,full_prediction_points=30,unselected_sent=0,
                nominal_duration_s=20/30,point_repeat=2,wire_hz=60,
                execution_start_s=start,first_udp_relative_s=float(wire[0]-start),
                last_udp_relative_s=float(wire[-1]-start),
                packet_intervals_ms=dict(min=float(np.diff(wire).min()*1000),
                                         median=float(np.median(np.diff(wire))*1000),max=float(np.diff(wire).max()*1000)),
                send_schedule_lag_ms=dict(min=float(lag.min()*1000),median=float(np.median(lag)*1000),max=float(lag.max()*1000)),
                arrival=get('arrival_wait_start'),position_reached=get('arrival_position_reached'),
                stopped=get('stop'),tail_observation=get('tail_execution'),
                axis_mapping=dict(ee0='physical right: action columns 7..12, SDK motors 0..5',
                                  ee1='physical left: action columns 0..5, SDK motors 6..11'),
                missing_in_cycle_events=['follower start command and parameters','jog/program speed override',
                                         'runtime motor limit readback','controller software build identity'],
                reference_checkout=dict(url='https://github.com/eHiollo/FluxVLA/tree/inference_1118',
                                        commit='3d506838e95ffcad22a602d28667d7deb75013af',
                                        configured_follower_percent=12,configured_jog_percent=100,
                                        configured_motor_acc_deg_s2=250,filter=False,
                                        note='Reference configuration supplies comparison hypotheses; not proof of historical effective startup settings'))
    return result


if __name__=='__main__':
    result=audit()
    (Path(__file__).resolve().parent/'data/source_audit.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps({k:result[k] for k in ['source_zip_sha256','first_udp_relative_s','last_udp_relative_s','missing_in_cycle_events']},ensure_ascii=False,indent=2))
