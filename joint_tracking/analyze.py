"""Unshifted, common-monotonic-clock tracking and completion measurements."""
import argparse
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.interpolate import CubicSpline


def columns(data, prefix):
    return np.column_stack([data[f'{prefix}{i}'] for i in range(12)])


def errors(actual, reference):
    e=actual-reference
    if not np.isfinite(e).all() or len(e)==0:
        raise ValueError('missing/non-finite position samples: never replace invalid feedback with zero')
    return dict(rms_deg=np.sqrt(np.mean(e**2,axis=0)).tolist(),
                peak_deg=np.max(np.abs(e),axis=0).tolist())


def first_sustained(t, condition, hold=.04):
    if len(t)<2 or not np.all(np.diff(t)>0):
        raise ValueError('nonmonotonic sampling clock')
    for i in np.flatnonzero(condition):
        end=np.searchsorted(t,t[i]+hold)
        if end<len(t) and condition[i:end+1].all() and np.max(np.diff(t[i:end+1]))<=.006:
            return float(t[i])
    return None


def analytic_limits(spline, xml_path):
    r=ET.parse(xml_path).getroot()
    motors=r.findall('.//MotorConfig')
    knots=spline.x
    # Exact extrema: derivative roots plus boundaries for positions and velocity.
    roots=spline.derivative().roots(extrapolate=False)
    vroots=spline.derivative(2).roots(extrapolate=False)
    result=[]
    for j,m in enumerate(motors):
        def grid(extra):
            return np.unique(np.r_[knots,extra[np.isfinite(extra)]])
        p=spline(grid(roots[j]))[:,j]
        v=spline(grid(vroots[j]),1)[:,j]
        a=spline(knots,2)[:,j]
        overshoot=0.0
        for k in range(len(knots)-1):
            ts=roots[j][(roots[j]>knots[k])&(roots[j]<knots[k+1])]
            if len(ts):
                ends=spline(knots[k:k+2])[:,j]
                vals=spline(ts)[:,j]
                overshoot=max(overshoot,float(np.max(np.r_[vals-max(ends),min(ends)-vals])))
        result.append(dict(axis=j,pmin_deg=float(p.min()),pmax_deg=float(p.max()),
                           vmax_deg_s=float(np.abs(v).max()),amax_deg_s2=float(np.abs(a).max()),
                           local_overshoot_deg=overshoot,
                           position_exceeded=bool(p.min()<np.rad2deg(float(m.get('min_pos'))) or
                                                  p.max()>np.rad2deg(float(m.get('max_pos')))),
                           velocity_exceeded=bool(v.max()>np.rad2deg(float(m.get('max_vel'))) or
                                                  v.min()<np.rad2deg(float(m.get('min_vel')))),
                           acceleration_exceeded=bool(a.max()>np.rad2deg(float(m.get('max_acc'))) or
                                                      a.min()<np.rad2deg(float(m.get('min_acc'))))))
    return result


def analyze(path, recording=None, plot=True):
    path=Path(path)
    meta=json.loads((path/'run.json').read_text())
    if meta['run_status']!='recorded' and 'origin_monotonic_ns' not in meta:
        result=dict(name=path.name,case=meta['case'],run_status=meta['run_status'],failure=meta.get('failure'),primary_timed_replay_started=False)
        (path/'metrics.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
        return result
    recording=Path(recording) if recording else path.parent/meta.get('recording_directory',path.name)
    obs=json.loads((recording/'observer.json').read_text())
    if obs['overflow']:
        raise ValueError('observer overflow; no acceptance result')
    data=np.genfromtxt(recording/'cycles.csv',delimiter=',',names=True)
    events=np.genfromtxt(recording/'events.csv',delimiter=',',names=True)
    origin=meta['origin_monotonic_ns']
    t=(data['monotonic_ns']-origin)*1e-9
    use=(t>=-.05)&(t<meta['analysis_end_s'])
    data=data[use];t=t[use]
    event_t=(events['monotonic_ns']-origin)*1e-9
    events=events[(event_t>=-.05)&(event_t<meta['analysis_end_s'])]
    all_t=t.copy();all_data=data.copy()
    # Stop/restart observations are retained in raw data; they cannot make a
    # missed original endpoint pass completion retroactively.
    main_end=meta.get('main_end_s',meta.get('analysis_end_s',meta['duration_s']+1.5))
    main=t<main_end
    data=data[main];t=t[main]
    event_t=(events['monotonic_ns']-origin)*1e-9
    events=events[event_t<main_end]
    if len(t)<3 or not np.all(np.diff(t)>0):
        raise ValueError('missing/nonmonotonic cycle samples')
    coverage_valid=t[0]<=0 and t[-1]>=meta['primary_deadline_s']+.04
    tr=np.load(path/'trajectory.npz',allow_pickle=False)
    knots,q=tr['knots'],tr['q']
    spline=CubicSpline(knots,q,bc_type='natural',axis=0)
    duration=meta['duration_s'];deadline=duration+.033
    model=np.rad2deg(columns(data,'model'))
    target=np.rad2deg(columns(data,'target'))
    feedback=np.rad2deg(columns(data,'virtual_feedback'))
    raw=q[np.clip(np.searchsorted(knots,t,side='right')-1,0,len(q)-1)]
    smooth=spline(np.clip(t,knots[0],knots[-1]))
    moving=(t>=0)&(t<duration)
    covered_knots=(knots>=t[0])&(knots<=t[-1])
    kt=np.column_stack([np.interp(knots[covered_knots],t,target[:,j]) for j in range(12)])
    report=dict(name=path.name,case=meta['case'],run_status=meta['run_status'],failure=meta.get('failure'),
                axis_order=['ee0_j'+str(j+1) for j in range(6)]+['ee1_j'+str(j+1) for j in range(6)],
                duration_s=duration,deadline_s=deadline,
                original_knots_unshifted=errors(kt,q[covered_knots]),original_knots_covered=int(covered_knots.sum()),
                original_zoh_unshifted=errors(target[moving],raw[moving]),
                interpolated_reference_unshifted=errors(target[moving],smooth[moving]),
                virtual_feedback_unshifted=errors(feedback[moving],raw[moving]),
                model_to_motor_max_deg=float(np.max(np.abs(model-target))),
                feedback_source='vendor_virtual_axis_only; invalid in production recorder',
                controller_errors=sorted(set(int(x) for x in data['error'] if x)),
                max_queue=int(data['queue'].max()),tg_left_max=float(data['tg_left'].max()),
                test_xml_sha256=hashlib.sha256((path/'kaanh.virtual.xml').read_bytes()).hexdigest(),
                completion={},spline_limits=analytic_limits(spline,path/'kaanh.virtual.xml'))
    report['user_contract']=('single_send_model_points' if meta['case']['mode']=='raw30' else 'historical_repeat_control' if meta['case']['mode'] in ('historical','repeat60') else 'external_interpolation_control')
    report['recommendation_eligible_input']=meta['case']['mode']=='raw30'
    report['deadline_interpretation']='original D+33ms diagnostic reference only; user relaxed hard 0.7s completion requirement'
    expected_plan={'follower_aj':1,'follower_aj_tg':2,'follower_aj_direct':3}[meta['case']['interface']]
    observed=set(int(x) for x in data['plan'][moving] if x)
    report['observed_plan_types']=sorted(observed)
    report['registration_matches']=observed=={expected_plan}
    dt=np.diff(t)
    report['sampling_acceptance_valid']=bool(coverage_valid and np.all(np.diff(data['cycle'])==1) and np.all(np.diff(t)<=.006))
    report['cycle_interval_ms']=dict(min=float(dt.min()*1000),median=float(np.median(dt)*1000),
                                     p99=float(np.percentile(dt,99)*1000),max=float(dt.max()*1000),
                                     gaps_over_6ms=int(np.count_nonzero(dt>.006)))
    v=np.gradient(target,t,axis=0)
    a=np.gradient(v,t,axis=0)
    report['output_velocity_peak_deg_s']=np.abs(v[moving]).max(axis=0).tolist()
    report['output_acceleration_peak_deg_s2']=np.abs(a[moving]).max(axis=0).tolist()
    end_error=np.max(np.abs(target-q[-1]),axis=1)
    eligible=(t>=knots[-1])
    for tol in (.01,.1,.3,.5,1):
        reached=first_sustained(t,eligible&(end_error<=tol))
        settled=first_sustained(t,eligible&(end_error<=tol)&(np.max(np.abs(v),axis=1)<=.5))
        report['completion'][str(tol)]=dict(first_sustained_s=reached,settled_s=settled,
                                           within_deadline=meta['run_status']=='recorded' and report['registration_matches'] and report['sampling_acceptance_valid'] and not report['controller_errors'] and reached is not None and reached<=deadline)
    report['spline_boundary']=dict(initial_step_peak_deg=float(np.max(np.abs(q[0]-tr['initial']))),
        start_velocity_deg_s=spline(knots[0],1).tolist(),
        end_velocity_to_hold_jump_deg_s=(-spline(knots[-1],1)).tolist(),
        note='C2 between original knots; final constant hold has a velocity discontinuity; no time scaling or clipping')
    report['endpoint_error_at_deadline_deg']=float(np.interp(deadline,t,end_error)) if t[-1]>=deadline else None
    report['endpoint_error_at_window_end_deg']=float(np.interp(duration,t,end_error)) if t[-1]>=duration else None
    report['packet_window_finished_s']=(meta['packet_window_finished_ns']-origin)*1e-9
    if len(events):
        consume=events[events['kind']==2]
        receives=events[events['kind']==1]
        tg=events[events['kind']==3]
        report['events']=dict(queue_add=len(receives),queue_consume=len(consume),tg_add=len(tg))
        if len(consume):
            cq=np.rad2deg(columns(consume,'pos'))
            final=np.max(np.abs(cq-q[-1]),axis=1)<1e-6
            report['final_target_consumed_s']=float((consume['monotonic_ns'][final][0]-origin)*1e-9) if final.any() else None
    # Same-host CLOCK_MONOTONIC allows direct wire-to-callback timing.
    sent=[json.loads(x) for x in (path/'sent.jsonl').read_text().splitlines()]
    receive=events[events['kind']==0]
    tg=events[events['kind']==3]
    add=events[events['kind']==1]
    report['packet_processing']=dict(sent=len(sent),callback_delivered=len(receive),tg_inserted=len(tg),
                                     ordinary_queue_added=len(add),all_processed=meta.get('all_packets_processed'))
    if 'end_ns' in events.dtype.names and len(tg):
        cost=(tg['end_ns']-tg['monotonic_ns'])*1e-6
        report['packet_processing']['tg_insert_ms']=dict(min=float(cost.min()),median=float(np.median(cost)),
                                                        p99=float(np.percentile(cost,99)),max=float(cost.max()))
    if len(receive)==len(sent) and sent:
        lag=(receive['monotonic_ns']-np.array([x['send_start_ns'] for x in sent]))*1e-6
        report['packet_processing']['wire_to_callback_ms']=dict(median=float(np.median(lag)),
                                                               p99=float(np.percentile(lag,99)),max=float(lag.max()))
        report['packet_processing']['last_callback_s']=float((receive['monotonic_ns'][-1]-origin)*1e-9)
    if len(add):report['packet_processing']['last_queue_add_s']=float((add['monotonic_ns'][-1]-origin)*1e-9)
    if sent and len(tg)<=len(sent):
        report['packet_processing']['processed_targets_match_sent_prefix']=bool(np.allclose(
            np.rad2deg(columns(tg,'pos')),np.array([x['target_deg'] for x in sent[:len(tg)]]).reshape(-1,12),rtol=0,atol=1e-7))
    # Position proximity alone may precede delivery of the last target. A timed
    # completion must also include all selected targets reaching the SDK path.
    input_complete=(float((add['end_ns'][-1]-origin)*1e-9)
                    if len(add)==len(sent) and sent else None)
    report['all_targets_available_s']=input_complete
    for completion in report['completion'].values():
        completion['position_within_deadline']=completion['within_deadline']
        completion['within_deadline']=bool(completion['within_deadline'] and
            input_complete is not None and input_complete<=deadline)
        completion['settled_within_deadline']=bool(completion['within_deadline'] and
            completion['settled_s'] is not None and completion['settled_s']<=deadline)
    if sent:
        schedule_lag=(np.array([x['send_start_ns'] for x in sent])-origin)*1e-6-np.array([x['scheduled_s'] for x in sent])*1000
        report['sender_deadline_lag_ms']=dict(median=float(np.median(schedule_lag)),p99=float(np.percentile(schedule_lag,99)),max=float(schedule_lag.max()))
    stops=[x for x in meta['commands'] if x['command']=='stop_follower' and x['start_ns']>=origin]
    if stops and len(all_t)>2 and np.all(np.diff(all_t)>0):
        stop_s=(stops[0]['start_ns']-origin)*1e-9
        velocity=np.gradient(np.rad2deg(columns(all_data,'target')),all_t,axis=0)
        quiet=first_sustained(all_t,(all_t>=stop_s)&(np.max(np.abs(velocity),axis=1)<=.5))
        final=meta.get('after_restart_state',{})
        report['stop_restart']=dict(first_stop_request_s=stop_s,low_speed_s=quiet,
            latency_ms=(quiet-stop_s)*1000 if quiet is not None else None,
            restart_stopped=final.get('robot_msg',{}).get('motion')=='Stopped',
            restart_inactive=not final.get('follower_msg',{}).get('running_state',True),
            note='restart tested after all sent UDP packets processed; does not certify restart with stale network backlog')
    # Diagnostic lag search only; no shift ever used for error or completion acceptance.
    lags=np.arange(0,1.001,.001)
    scores=[]
    for lag in lags:
        shifted=np.column_stack([np.interp(knots+lag,t,target[:,j]) for j in range(12)])
        scores.append(np.mean((shifted-q)**2))
    report['diagnostic_lag_search_censored']=bool(np.argmin(scores)==len(lags)-1)
    report['diagnostic_lag_search_max_ms']=1000
    report['diagnostic_best_lag_ms']=float(lags[np.argmin(scores)]*1000) if t[-1]>=knots[-1]+1 else None
    planner=data['plan']==1
    if planner.any() and 'vmax0' in data.dtype.names:
        for key in ('vmax','amax','dmax'):
            values=columns(data,key)[planner]
            report['effective_'+key+'_rad']=np.nanmax(values,axis=0).tolist()
        report['planner_dt_s']=sorted(set(float(x) for x in data['planner_dt'][planner] if x))
    boundaries=[]
    for boundary in np.arange(20,len(q),20)/30:
        i=np.argmin(np.abs(t-boundary))
        boundaries.append(dict(time_s=float(boundary),max_error_deg=float(np.max(np.abs(target[i]-smooth[i]))),
                               speed_deg_s=v[i].tolist(),reference_speed_deg_s=spline(boundary,1).tolist(),queue=int(data['queue'][i]),
                               near_stop_with_moving_reference=bool(np.max(np.abs(v[i]))<.5 and np.max(np.abs(spline(boundary,1)))>1)))
    report['constructed_block_boundaries']=boundaries
    (path/'metrics.json').write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    if plot:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig,axes=plt.subplots(4,3,figsize=(15,11),sharex=True)
        for j,ax in enumerate(axes.ravel()):
            ax.step(knots,q[:,j],where='post',color='gray',label='30 Hz original')
            ax.plot(t,smooth[:,j],'--',lw=.8,label='C2 reference')
            ax.plot(t,target[:,j],lw=1,label='motor target')
            ax.plot(t,feedback[:,j],lw=.7,alpha=.6,label='virtual feedback')
            ax.axvline(duration,color='black',ls=':');ax.axvline(deadline,color='red',ls=':')
            ax.set(title=report['axis_order'][j],ylabel='deg',xlim=(-.03,t[-1]))
        axes[0,0].legend(fontsize=7);fig.suptitle(path.name+' | unshifted monotonic timeline')
        fig.tight_layout();fig.savefig(path/'tracking.png',dpi=130);plt.close(fig)
        fig,ax=plt.subplots(3,1,figsize=(11,7),sharex=True)
        ax[0].plot(t,v);ax[0].set_ylabel('velocity deg/s')
        ax[1].plot(t,a);ax[1].set_ylabel('accel deg/s²')
        ax[2].plot(t,data['queue'],label='queue depth');ax[2].plot(t,data['tg_left'],label='TG remaining s')
        ax[2].legend();ax[2].set_xlabel('seconds on original timeline')
        fig.tight_layout();fig.savefig(path/'dynamics.png',dpi=130);plt.close(fig)
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('run',type=Path);p.add_argument('--recording',type=Path)
    p.add_argument('--no-plot',action='store_true');a=p.parse_args()
    print(json.dumps(analyze(a.run,a.recording,not a.no_plot),ensure_ascii=False,indent=2))
