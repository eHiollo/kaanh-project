"""Unshifted custom Plan metrics, checked against the SDK motor targets."""
import argparse
import json
from pathlib import Path
import numpy as np
from analyze import columns, errors, first_sustained


def analyze(folder, plot=True):
    folder=Path(folder);run=json.loads((folder/'run.json').read_text())
    if run['run_status']!='recorded':raise ValueError(run.get('failure','replay failed'))
    rec=folder.parent/run['recording_directory'];origin=run['origin_monotonic_ns']
    meta=json.loads((rec/'stream_1_status.json').read_text())
    assert not meta['overflow'] and meta['virtual_feedback'] and not meta['production_feedback_valid']
    core=np.genfromtxt(rec/'stream_1_cycles.csv',delimiter=',',names=True)
    event=np.atleast_1d(np.genfromtxt(rec/'stream_1_events.csv',delimiter=',',names=True))
    vendor=np.atleast_1d(np.genfromtxt(rec/'events.csv',delimiter=',',names=True,usecols=['monotonic_ns','kind']))
    in_stream=(vendor['monotonic_ns']>=origin)&(vendor['monotonic_ns']<run['stop_confirmed_ns'])
    vendor_tg_calls=int(np.count_nonzero(in_stream&(vendor['kind']==3)))
    sdk=np.genfromtxt(rec/'cycles.csv',delimiter=',',names=True,
                      usecols=['monotonic_ns','cycle','error']+[p+str(j) for p in ('target','virtual_feedback') for j in range(12)])
    # Both records refer to the same strategy execution, before the bus send.
    # This matches cycle identity; it does not shift a target/error time axis.
    k=np.searchsorted(core['monotonic_ns'],sdk['monotonic_ns'],side='right')-1
    use=(k>=0)&(k<len(core));sdk=sdk[use];k=k[use]
    use=(sdk['monotonic_ns']-core['monotonic_ns'][k])<3e6;sdk=sdk[use];k=k[use]
    t=(sdk['monotonic_ns']-origin)*1e-9;ct=(core['monotonic_ns']-origin)*1e-9
    motor=np.rad2deg(columns(sdk,'target'));planned=np.rad2deg(columns(core,'target')[k])
    assert len(t)>20 and np.all(np.diff(t)>0)
    tr=np.load(folder/'trajectory.npz');knots,q=tr['knots'],tr['q']
    moving=(t>=0)&(t<run['duration_s'])
    zoh=q[np.clip(np.searchsorted(knots,t,side='right')-1,0,len(q)-1)]
    pva=[np.rad2deg(columns(core,p)) for p in ('target','velocity','acceleration')]
    cdt=np.diff(ct);jerk=np.diff(pva[2],axis=0)/.004
    norm_error=np.max(np.abs(motor-q[-1]),axis=1)
    velocity=pva[1][k]
    covered=(knots>=t[0])&(knots<=t[-1])
    result=dict(name=folder.name,run_status=run['run_status'],duration_s=run['duration_s'],
        vendor_tg_calls_during_stream=vendor_tg_calls,
        configured_buffer_s=run['delay_s'],original_timeline_unshifted=errors(motor[moving],zoh[moving]),
        virtual_feedback_unshifted=errors(np.rad2deg(columns(sdk,'virtual_feedback'))[moving],zoh[moving]),
        motor_vs_plan_peak_deg=float(np.abs(motor-planned).max()),
        original_knots_unshifted=errors(np.column_stack([np.interp(knots[covered],t,motor[:,j]) for j in range(12)]),q[covered]),
        original_knots_covered=int(covered.sum()),observed_end_s=float(t[-1]),
        controller_errors=sorted(set(int(x) for x in sdk['error'] if x)),
        cycle_interval_ms=dict(min=float(cdt.min()*1000),max=float(cdt.max()*1000),median=float(np.median(cdt)*1000),gaps_over_6ms=int((cdt>.006).sum())),
        execution_cost_us=dict(median=float(np.median(core['cost_ns'])/1000),p99=float(np.percentile(core['cost_ns'],99)/1000),max=float(core['cost_ns'].max()/1000)),
        velocity_peak_deg_s=np.abs(pva[1]).max(axis=0).tolist(),acceleration_peak_deg_s2=np.abs(pva[2]).max(axis=0).tolist(),
        jerk_peak_deg_s3=np.abs(jerk).max(axis=0).tolist(),constraint_cycles=int(core['constraint_cycles'].max()),
        reference_model_clock_note=f"{run['delay_s']}s configured buffer and bounded tracking are reported explicitly; no posthoc time shift",
        stop_reason=int(core['reason'][-1]),before_stop=run['before_stop'],after_stop=run['after_stop'],
        restart=run['restart_before_stop'],feedback_source='all virtual axes only; not production-valid feedback',completion={})
    result['sampling_valid']=bool(np.all(np.diff(sdk['cycle'])==1) and (np.diff(t)<=.006).all() and (cdt<=.006).all())
    cmoving=(ct>=0)&(ct<run['duration_s'])
    ref=np.rad2deg(columns(core,'reference'))
    result['interpolated_reference_unshifted']=errors(pva[0][cmoving],ref[cmoving])
    result['output_outside_source_range_deg']=np.maximum(np.maximum(q.min(axis=0)-pva[0].min(axis=0),pva[0].max(axis=0)-q.max(axis=0)),0).tolist()
    tail=(t>=knots[-1]+run['delay_s'])
    result['endpoint_overshoot_deg']=np.maximum((motor[tail]-q[-1])*np.sign(q[-1]-q[-2]),0).max(axis=0).tolist() if tail.any() and run['before_stop']['reason']==0 else None
    # Reference feasibility is separate from the bounded motor output. These
    # finite differences describe sampled reference demand, never acceptance
    # against a smoothed or shifted substitute for the original model points.
    rv=np.diff(ref,axis=0)/.004;ra=np.diff(rv,axis=0)/.004
    result['sampled_reference_demand']=dict(
        method='4ms finite differences; diagnostic only',
        velocity_peak_deg_s=np.abs(rv).max(axis=0).tolist(),
        acceleration_peak_deg_s2=np.abs(ra).max(axis=0).tolist(),
        exceeds_motor_velocity=bool(any(rv[:,j].min()<m['min_vel'] or rv[:,j].max()>m['max_vel'] for j,m in enumerate(run['effective_motor_configuration']))),
        exceeds_motor_acceleration=bool(any(ra[:,j].min()<-run['motor_acc_deg_s2'] or ra[:,j].max()>run['motor_acc_deg_s2'] for j in range(12))),
        exceeds_motor_position=bool(any(ref[:,j].min()<m['min_pos'] or ref[:,j].max()>m['max_pos'] for j,m in enumerate(run['effective_motor_configuration']))),
        overshoot_outside_source_range_deg=np.maximum(np.maximum(q.min(axis=0)-ref.min(axis=0),ref.max(axis=0)-q.max(axis=0)),0).tolist())
    for tol in (.01,.1,.3,.5,1):
        result['completion'][str(tol)]=dict(
            position_s=first_sustained(t,(t>=knots[-1])&(norm_error<=tol)),
            settled_s=first_sustained(t,(t>=knots[-1])&(norm_error<=tol)&(np.max(np.abs(velocity),axis=1)<=.5)))
    sent=[json.loads(x) for x in (folder/'sent.jsonl').read_text().splitlines()]
    by_index={x['index']:x for x in sent};lags=[];to_rt=[]
    for e in event:
        i=int(e['index']);assert i in by_index
        np.testing.assert_allclose(np.rad2deg([e['pos'+str(j)] for j in range(12)]),by_index[i]['target_deg'],atol=1e-8)
        lags.append((e['monotonic_ns']-by_index[i]['send_start_ns'])*1e-6)
        available=np.flatnonzero(core['consumed'][k]>=i+1)
        if len(available):to_rt.append((sdk['monotonic_ns'][available[0]]-e['monotonic_ns'])*1e-6)
    stats=lambda a:dict(median=float(np.median(a)),p99=float(np.percentile(a,99)),max=float(np.max(a))) if len(a) else None
    result['transport']=dict(sent=len(sent),received=len(event),wire_to_receiver_ms=stats(lags),receiver_to_rt_ms=stats(to_rt),
        receive_parse_us=stats((event['end_ns']-event['monotonic_ns'])*1e-3),
        last_received_s=float((event['monotonic_ns'][-1]-origin)*1e-9) if len(event) else None)
    timed=(core['state']==2)|(core['state']==3)
    result['model_clock_stretch_peak_s']=float(np.abs(core['model_s'][timed]-
        ((core['monotonic_ns'][timed]-event['monotonic_ns'][0])*1e-9-run['delay_s'])).max()) if timed.any() else None
    boundaries=[]
    for index in range(20,len(q),20):
        at=knots[index]+run['delay_s']+(event['monotonic_ns'][0]-origin)*1e-9
        nearest=int(np.argmin(np.abs(ct-at)))
        reference_speed=(q[index+1]-q[index-1])/(2*run['input_dt_s'])
        actual_speed=pva[1][nearest]
        boundaries.append(dict(model_s=float(knots[index]),controller_s=float(ct[nearest]),
            reference_speed_peak_deg_s=float(np.abs(reference_speed).max()),
            actual_speed_peak_deg_s=float(np.abs(actual_speed).max()),
            implicit_pause=bool(np.abs(reference_speed).max()>1 and np.abs(actual_speed).max()<.5)))
    result['block_boundaries']=boundaries
    result['bounds_respected']=bool(all(max(v)<=run['jerk_deg_s3']+1e-7 for v in [result['jerk_peak_deg_s3']]) and
        max(result['acceleration_peak_deg_s2'])<=run['motor_acc_deg_s2']*.9+1e-7 and
        all(pva[1][:,j].min()>=m['min_vel']*.9-1e-7 and pva[1][:,j].max()<=m['max_vel']*.9+1e-7
            for j,m in enumerate(run['effective_motor_configuration'])))
    expected_reason=2 if run.get('omit_final') else {'gap':3,'stop_midway':1}.get(run['disturbance'],0)
    expected_reasons={2,3} if run['disturbance']=='gap' else {expected_reason}
    before=run['before_stop']
    result['behavior_matches_case']=bool(before['reason'] in expected_reasons and
        before['state']==(3 if expected_reason==0 else 5) and
        (run['disturbance']=='gap' or before['received']==len(sent)==before['consumed']))
    result['verified']=bool(result['sampling_valid'] and result['bounds_respected'] and result['behavior_matches_case'] and vendor_tg_calls==0 and
        result['motor_vs_plan_peak_deg']<1e-7 and not result['controller_errors'] and
        not run['after_stop']['active'] and run['after_stop']['state']==5 and
        run['restart_before_stop']['received']==1 and run['restart_before_stop']['rejected']>=1)
    (folder/'metrics.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    if plot:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        from report import configure_plot
        configure_plot()
        fig,axes=plt.subplots(4,3,figsize=(15,11),sharex=True,layout='constrained')
        for j,ax in enumerate(axes.ravel()):
            ax.step(np.r_[knots,t[-1]],np.r_[q[:,j],q[-1,j]],where='post',lw=.8,c='#303e50',ls='--',label='原始30Hz目标')
            ax.plot(t,motor[:,j],lw=1,c='#258aa1',label='SDK电机目标')
            ax.plot(t,np.rad2deg(columns(sdk,'virtual_feedback')[:,j]),lw=.6,alpha=.6,c='#b27d46',label='虚拟反馈')
            ax.axvline(run['duration_s'],c='#c9564a',ls=':',lw=.8)
            ax.set(title=f"ee{j//6}_j{j%6+1}",ylabel='角度（°）')
        axes[0,0].legend(fontsize=7);fig.supxlabel('原始动作时间（s）；无事后平移');fig.suptitle(folder.name+'｜每个点一次｜控制器缓冲与限幅延迟全部计入')
        fig.savefig(folder/'tracking.png',dpi=140);plt.close(fig)
        fig,ax=plt.subplots(5,1,figsize=(12,12),sharex=True,layout='constrained')
        for i,values in enumerate((pva[1],pva[2],np.vstack([jerk,jerk[-1]]))):ax[i].plot(ct,values,lw=.8)
        for axis,label in zip(ax,['速度（°/s）','加速度（°/s²）','加速度变化率（°/s³）','接收 / RT缓存点数','状态']):axis.set_ylabel(label);axis.grid(alpha=.15)
        ax[3].plot((event['monotonic_ns']-origin)*1e-9,np.arange(1,len(event)+1),label='接收');ax[3].plot(ct,core['consumed'],ls=':',label='进入RT缓存');ax[3].legend()
        ax[4].step(ct,core['state'],where='post');ax[4].set_xlabel('原始动作时间（s）')
        fig.suptitle(folder.name+'｜动态、目标处理进度与停止状态');fig.savefig(folder/'dynamics.png',dpi=140);plt.close(fig)
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('result',type=Path);p.add_argument('--no-plot',action='store_true')
    a=p.parse_args();print(json.dumps(analyze(a.result,not a.no_plot),ensure_ascii=False,indent=2))
