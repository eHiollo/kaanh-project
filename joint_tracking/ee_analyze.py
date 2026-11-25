"""EE errors on the actual UDP receipt timeline; never shift acceptance curves."""
import argparse
import json
from pathlib import Path
import subprocess
import numpy as np
from scipy.spatial.transform import Rotation
from prepare import ROOT


def fk(q,xml,work,name):
    source=work/(name+'_q.csv');out=work/(name+'_poses.csv')
    np.savetxt(source,q,delimiter=',')
    subprocess.run([str(ROOT/'build/joint-tracking/ee_fk'),str(xml),str(source),str(out)],check=True)
    return np.loadtxt(out,delimiter=',',ndmin=2).reshape((-1,2,7))


def error(actual,reference):
    translation=np.linalg.norm(actual[:,:,:3]-reference[:,:,:3],axis=2)*1000
    angle=np.empty(translation.shape)
    for arm in range(2):
        a=Rotation.from_quat(actual[:,arm,3:]);b=Rotation.from_quat(reference[:,arm,3:])
        angle[:,arm]=(b.inv()*a).magnitude()*180/np.pi
    return dict(translation_rms_mm=np.sqrt(np.mean(translation**2,axis=0)).tolist(),translation_peak_mm=translation.max(axis=0).tolist(),orientation_rms_deg=np.sqrt(np.mean(angle**2,axis=0)).tolist(),orientation_peak_deg=angle.max(axis=0).tolist())


def analyze(source,output):
    output.mkdir(parents=True,exist_ok=True)
    data=json.loads((source/'ee_virtual.json').read_text());xml=Path(data['runtime'])/'kaanh.xml'
    result=dict(time_axis='original monotonic UDP receipt times, zero-order-held raw targets; no phase shift',feedback_scope='SDK virtual actualPos only, never real motor accuracy',runs=[])
    for run in data['runs']:
        sid=run['stream_id'];prefix='stream_'+str(sid)
        cycles=np.genfromtxt(source/(prefix+'_cycles.csv'),delimiter=',',names=True,ndmin=1)
        events=np.genfromtxt(source/(prefix+'_ee_events.csv'),delimiter=',',names=True,ndmin=1)
        accepted=events[events['reason']==0]
        record=dict(name=run['name'],source_kind=run['source_kind'],stream_id=sid,points=len(run['frames']))
        result['runs'].append(record)
        if 'expected_failure' in run:record['expected_reason']=run['expected_failure']['reason']
        if not len(accepted):
            record.update(expected_reason=run['expected_failure']['reason'],max_command_speed_deg_s=float(np.max(np.abs(np.array([cycles['velocity'+str(j)] for j in range(12)])))*180/np.pi))
            continue
        raw=np.array([[accepted[f'ee{i}_{j}'] for i in range(2) for j in range(7)]]).reshape(2,7,-1).transpose(2,0,1)
        t=cycles['monotonic_ns'];et=accepted['monotonic_ns'];mask=t>=et[0]
        q=np.stack([cycles['target'+str(j)] for j in range(12)],axis=1)
        feedback=np.stack([cycles['virtual_feedback'+str(j)] for j in range(12)],axis=1)
        v=np.stack([cycles['velocity'+str(j)] for j in range(12)],axis=1)
        a=np.stack([cycles['acceleration'+str(j)] for j in range(12)],axis=1)
        poses=fk(q,xml,output,prefix+'_command');fb=fk(feedback,xml,output,prefix+'_virtual_feedback')
        indices=np.clip(np.searchsorted(et,t[mask],side='right')-1,0,len(et)-1);reference=raw[indices]
        record['command_fk_error']=error(poses[mask],reference)
        moving=(t[mask]<=et[-1]);record['motion_window_command_fk_error']=error(poses[mask][moving],reference[moving])
        record['virtual_feedback_fk_error']=error(fb[mask],reference)
        times=(t-et[0])*1e-9
        table=np.concatenate([times[:,None],poses.reshape((-1,14)),fb.reshape((-1,14))],axis=1)
        np.savetxt(output/(prefix+'_timeline.csv'),table,delimiter=',',header='time_from_first_receive_s,'+','.join(f'{kind}_ee{i}_{j}' for kind in ('command','virtual_feedback') for i in range(2) for j in range(7)),comments='')
        band_deg=run['started']['parameters']['endpoint_tolerance_deg'];record['endpoint_joint_capture_band_deg']=band_deg
        record['receive_span_s']=float((et[-1]-et[0])*1e-9)
        record['ik_us_p50_p95_max']=np.percentile(accepted['ik_ns']*.001,[50,95,100]).tolist()
        record['receive_processing_us_p50_p95_max']=np.percentile((accepted['end_ns']-et)*.001,[50,95,100]).tolist()
        record['cycle_ms_p50_p99_max']=np.percentile(np.diff(t)*1e-6,[50,99,100]).tolist()
        record['plan_cost_us_max']=float(cycles['cost_ns'].max()*.001)
        record['peak_joint_speed_deg_s']=(np.max(np.abs(v),axis=0)*180/np.pi).tolist()
        record['peak_joint_acceleration_deg_s2']=(np.max(np.abs(a),axis=0)*180/np.pi).tolist()
        jerk=np.diff(a,axis=0)/.004*180/np.pi
        record['peak_joint_jerk_deg_s3_nominal4ms']=np.max(np.abs(jerk),axis=0).tolist()
        record['joint_jerk_rms_deg_s3_nominal4ms']=float(np.sqrt(np.mean(jerk**2)))
        record['queue_depth_max']=int(cycles['queue_depth'].max())
        processing_us=(accepted['end_ns']-et)*.001
        quarter=max(1,len(accepted)//4)
        record['first_last_quarter_receive_processing_p95_us']=[float(np.percentile(processing_us[:quarter],95)),float(np.percentile(processing_us[-quarter:],95))]
        frame_ns=np.array([f['send_ns'] for f in run['frames'][:len(accepted)]])
        record['sender_to_receive_us_p50_p95_max']=np.percentile((et-frame_ns)*.001,[50,95,100]).tolist()
        # Last already solved target; evaluate all axes in the same capture band.
        joint_events=np.genfromtxt(source/(prefix+'_events.csv'),delimiter=',',names=True,ndmin=1)
        last_q=np.array([joint_events['pos'+str(j)][-1] for j in range(12)])
        settled=(np.max(np.abs(q-last_q),axis=1)<=np.deg2rad(band_deg)+1e-9)&(np.max(np.abs(v),axis=1)<=np.deg2rad(.5))&(t>=et[-1])
        persistent=np.logical_and.accumulate(settled[::-1])[::-1]
        first=np.flatnonzero(persistent)
        if len(first):
            idx=first[0];record['tail_to_joint_capture_settle_ms']=float((t[idx]-et[-1])*1e-6)
            record['first_packet_to_settle_s']=float((t[idx]-et[0])*1e-9)
        record['last_endpoint_command_error']=error(poses[-1:],raw[-1:])
        position_distance=np.linalg.norm(poses[:,:,:3]-raw[-1:,:,:3],axis=2)
        angles=np.zeros((len(poses),2))
        for arm in range(2):angles[:,arm]=(Rotation.from_quat(raw[-1,arm,3:]).inv()*Rotation.from_quat(poses[:,arm,3:])).magnitude()
        ee_near=(position_distance.max(axis=1)<=.001)&(angles.max(axis=1)<=np.deg2rad(.1))&(np.max(np.abs(v),axis=1)<=np.deg2rad(.5))&(t>=et[-1])
        hit=np.flatnonzero(np.logical_and.accumulate(ee_near[::-1])[::-1])
        record['tail_to_ee_1mm_and_slow_ms']=float((t[hit[0]]-et[-1])*1e-6) if len(hit) else None

        full_stop=(np.max(np.abs(v),axis=1)<=1e-10)&(np.max(np.abs(a),axis=1)<=1e-9)&(t>=et[-1])
        full_hit=np.flatnonzero(np.logical_and.accumulate(full_stop[::-1])[::-1])
        if len(full_hit):
            record['tail_to_full_stop_ms']=float((t[full_hit[0]]-et[-1])*1e-6)
            record['first_packet_to_full_stop_s']=float((t[full_hit[0]]-et[0])*1e-9)
        ptol=run['started'].get('endpoint_position_tolerance_m',.001)
        atol=run['started'].get('endpoint_orientation_tolerance_rad',np.deg2rad(.1))
        record['declared_position_tolerance_mm']=float(ptol*1000)
        record['declared_orientation_tolerance_deg']=float(atol*180/np.pi)
        band_stop=full_stop&(position_distance.max(axis=1)<=ptol+1e-12)&(angles.max(axis=1)<=atol+1e-12)
        band_hit=np.flatnonzero(np.logical_and.accumulate(band_stop[::-1])[::-1])
        record['tail_to_declared_ee_band_and_full_stop_ms']=float((t[band_hit[0]]-et[-1])*1e-6) if len(band_hit) else None
        if 'finished' in run:
            record['declared_ee_endpoint_passed']=bool(position_distance[-1].max()<=ptol+1e-12 and angles[-1].max()<=atol+1e-12)

        if run['name']=='two_blocks':
            tails=[]
            for last,next_first in [(19,20),(39,None)]:
                goal=np.array([joint_events['pos'+str(j)][last] for j in range(12)])
                window=(t>=et[last])&((t<et[next_first]) if next_first is not None else True)
                indices_window=np.flatnonzero(window)
                good=(np.max(np.abs(q[window]-goal),axis=1)<=np.deg2rad(band_deg)+1e-9)&(np.max(np.abs(v[window]),axis=1)<=np.deg2rad(.5))
                persistent_good=np.logical_and.accumulate(good[::-1])[::-1];hits=np.flatnonzero(persistent_good)
                tails.append(float((t[indices_window[hits[0]]]-et[last])*1e-6) if len(hits) else None)
            record['each_block_tail_ms']=tails
            full_tails=[];block_errors=[]
            for last,next_first in [(19,20),(39,None)]:
                window=(t>=et[last])&((t<et[next_first]) if next_first is not None else True)
                ids=np.flatnonzero(window)
                good=(np.max(np.abs(v[window]),axis=1)<=1e-10)&(np.max(np.abs(a[window]),axis=1)<=1e-9)
                hits=np.flatnonzero(np.logical_and.accumulate(good[::-1])[::-1])
                full_tails.append(float((t[ids[hits[0]]]-et[last])*1e-6) if len(hits) else None)
                block_errors.append((np.linalg.norm(poses[ids[-1],:,:3]-raw[last,:,:3],axis=1)*1000).tolist())
            record['each_block_full_stop_ms']=full_tails;record['each_block_endpoint_position_mm']=block_errors
        # Diagnostic lag only: never use this shifted curve in the errors above.
        grid=np.arange(0,.301,.004);score=[]
        for lag in grid:
            ridx=np.clip(np.searchsorted(et,t[mask]-lag*1e9,side='right')-1,0,len(et)-1)
            score.append(np.mean((poses[mask,:,:3]-raw[ridx,:,:3])**2))
        record['diagnostic_translation_lag_ms']=float(grid[np.argmin(score)]*1000)
        if len(et)>=100:
            scores=[]
            for low,high in [(et[0],et[len(et)//4]),(et[3*len(et)//4],et[-1])]:
                local=(t>=low)&(t<=high);values=[]
                for lag in grid:
                    ridx=np.clip(np.searchsorted(et,t[local]-lag*1e9,side='right')-1,0,len(et)-1)
                    values.append(np.mean((poses[local,:,:3]-raw[ridx,:,:3])**2))
                scores.append(float(grid[np.argmin(values)]*1000))
            record['diagnostic_first_last_quarter_lag_ms']=scores
        record['nominal4ms_limits_passed']=bool(np.max(np.abs(a))*180/np.pi<=450+1e-6 and np.max(np.abs(jerk))<=12000+1e-5 and all(np.max(np.abs(v[:,j]))*180/np.pi<= (135 if j%6<3 else 162)+1e-6 for j in range(12)))
        if run['name']=='derived_real30':
            original=np.loadtxt(source/'derived_real30_joint.csv',delimiter=',')
            recovered=np.stack([joint_events['pos'+str(j)] for j in range(12)],axis=1)
            record['ik_recovered_original_joint_max_error_rad']=float(np.max(np.abs(recovered-original)))
    (output/'metrics.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(result,ensure_ascii=False,indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('source',type=Path);p.add_argument('output',type=Path);args=p.parse_args();analyze(args.source,args.output)
