"""Offline-only tracking optimization. Never starts an SDK/controller process."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import itertools
import json
from pathlib import Path
import subprocess
import numpy as np
from analyze import errors,first_sustained

ROOT=Path(__file__).resolve().parents[1]
FIELDS=15+8*12
VECTORS=['p','v','a','reference','reference_v','reference_a','estimated_v','estimated_a']
def read(path):return json.loads(Path(path).read_text())
def write(path,data):Path(path).write_text(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def vector(data,key):return data[:,15+12*VECTORS.index(key):27+12*VECTORS.index(key)]
def pack_trace(data):
    """Lossless byte-plane transpose for compact gzip archives (IEEE754 unchanged)."""
    columns=np.ascontiguousarray(data.T,dtype='<f8')
    return np.array([len(data)],dtype='<u8').tobytes()+columns.view('u1').reshape(FIELDS,len(data),8).transpose(0,2,1).tobytes()


def load_trace(path):
    path=Path(path)
    if path.exists():return np.fromfile(path,dtype='<f8').reshape(-1,FIELDS)
    return unpack_trace(path.with_suffix('.shuffle8').read_bytes())


def unpack_trace(packed):
    rows=int(np.frombuffer(packed[:8],dtype='<u8')[0])
    if rows<1 or rows>1000000 or len(packed)!=8+FIELDS*rows*8:raise ValueError('invalid packed trace')
    columns=np.frombuffer(packed[8:],dtype='u1').reshape(FIELDS,8,rows).transpose(0,2,1).copy()
    return columns.view('<f8').reshape(FIELDS,rows).T


def save_scenario(folder,meta,ticks,events,actions,initial,limits,q,knots,expected=None):
    folder.mkdir(parents=True,exist_ok=False)
    with (folder/'input.txt').open('w') as out:
        out.write(f'{len(ticks)} {len(events)} {len(actions)}\n')
        out.write(' '.join(format(x,'.17g') for x in initial)+'\n')
        np.savetxt(out,limits,fmt='%.17g')
        for t in ticks:out.write(str(int(t))+'\n')
        for consume,receive,stream,index,final,hold,values in events:
            out.write(f'{int(consume)} {int(receive)} {stream} {index} {int(final)} {int(hold)} '+' '.join(format(x,'.17g') for x in values)+'\n')
        for time,kind,stream in actions:out.write(f'{int(time)} {kind} {stream}\n')
    np.savez_compressed(folder/'truth.npz',q=q,knots=knots,initial=initial,limits=limits)
    meta.update(source_zip_sha256=sha(ROOT/'joint_tracking/data/model_action_sample.zip'),input_sha256=sha(folder/'input.txt'),truth_sha256=sha(folder/'truth.npz'),
        input_dt_s=1/30,buffer_s=.04,cycle_s=.004,single_send=True,unselected_points=0,gripper_io=False,
        physical_mapping='right ee0 axes0..5; left ee1 axes6..11',binary_columns=FIELDS)
    write(folder/'scenario.json',meta)
    if expected is not None:np.savez_compressed(folder/'sdk_expected.npz',**expected)


def prepare(root):
    data_root=root/'inputs';data_root.mkdir(parents=True,exist_ok=False)
    source=ROOT/'joint_tracking/results/smooth40-v1'
    for name in ['timed_raw30','timed_blocks3','timed_bounded10','timed_bounded50','timed_jitter']:
        folder=source/name;run=read(folder/'run.json');rec=source/run['recording_directory']
        core=np.genfromtxt(rec/'stream_1_cycles.csv',delimiter=',',names=True)
        ev=np.atleast_1d(np.genfromtxt(rec/'stream_1_events.csv',delimiter=',',names=True))
        col=lambda prefix:np.column_stack([core[prefix+str(j)] for j in range(12)])
        limits=[]
        for m in run['effective_motor_configuration']:
            limits.append(np.deg2rad([m['min_pos'],m['max_pos'],m['min_vel']*.9,m['max_vel']*.9,m['min_acc']*.9,m['max_acc']*.9,5000]))
        events=[]
        for event in ev:
            index=int(event['index']);row=int(np.flatnonzero(core['consumed']>=index+1)[0])
            events.append((core['monotonic_ns'][row],event['monotonic_ns'],1,index,index==len(ev)-1,False,[event['pos'+str(j)] for j in range(12)]))
        stop=np.flatnonzero(core['reason']==1);actions=[(core['monotonic_ns'][stop[0]],1,1)] if len(stop) else []
        tr=np.load(folder/'trajectory.npz')
        expected={key:col(prefix) for key,prefix in [('p','target'),('v','velocity'),('a','acceleration'),('reference','reference')]}
        save_scenario(data_root/name,dict(name=name,origin_ns=run['origin_monotonic_ns'],duration_s=run['duration_s'],
            constructed=run['constructed'],timing_source='recorded SDK consumption cycles and receipt timestamps',
            source_run=str(folder.relative_to(ROOT)),source_plan_sha256=run['plan_sha256'],disturbance=run['disturbance'],normal=True),
            core['monotonic_ns'],events,actions,col('target')[0],np.array(limits),tr['q'],tr['knots'],expected)
    original=np.load(data_root/'timed_raw30/truth.npz');q0=original['q'];initial=original['initial'];limits=original['limits']
    origin=read(data_root/'timed_raw30/scenario.json')['origin_ns']
    rng=np.random.default_rng(20261125)
    variants={
        'reversal':np.concatenate([q0,q0[-2::-1],q0[1:]]),
        'noisy_points':q0+np.r_[0,rng.normal(0,.01,len(q0)-1)][:,None]*np.array([1,.1,.8,.6,.5,.7,1,.3,.9,.8,.4,.6]),
        'gap':q0.copy(),'stall20ms':q0.copy(),'stop_restart':q0.copy(),
        'constant_velocity':np.tile(q0[0],(150,1))}
    variants['constant_velocity'][:,0]+=np.arange(150)*4/30
    for name,q in variants.items():
        n=len(q);knots=np.arange(n)/30;duration=n/30
        end=max(duration+1.2,3.4 if name=='stop_restart' else 0)
        ticks=np.arange(origin-52_000_000,origin+round(end*1e9),4_000_000,dtype=np.int64)
        events=[]
        for i,values in enumerate(q):
            if name=='gap' and 8<=i<=10:continue
            received=origin+round(i/30*1e9)+60_000+(20_000_000 if name=='stall20ms' and i in (8,9) else 0)
            consume=ticks[0]+int(np.ceil((received-ticks[0])/4_000_000))*4_000_000
            events.append((consume,received,1,i,i==n-1,False,np.deg2rad(values)))
        actions=[]
        if name=='stop_restart':
            actions=[(origin+300_000_000,1,1),(origin+1_800_000_000,2,2),(origin+2_800_000_000,1,2)]
            events.append((origin+1_820_000_000,origin+1_820_000_000,1,0,True,0,initial))
            for i,delta in enumerate(q0-q0[0]):
                received=origin+1_824_000_000+round(i/30*1e9)
                consume=ticks[0]+int(np.ceil((received-ticks[0])/4_000_000))*4_000_000
                events.append((consume,received,2,i,i==len(q0)-1,2,np.deg2rad(delta)))
        events.sort(key=lambda e:(e[0],e[1]))
        save_scenario(data_root/name,dict(name=name,origin_ns=origin,duration_s=duration,constructed=True,
            timing_source='deterministic constructed transport; 30Hz send-once; fixed 4ms consumer',
            normal=name not in ('gap','stall20ms','stop_restart'),disturbance=name),ticks,events,actions,initial,limits,q,knots)


def replay(root,name,config,tag,unlimited=False):
    source=root/'inputs'/name;dest=root/'runs'/tag/name;dest.mkdir(parents=True,exist_ok=True)
    args=[str(ROOT/'build/joint-tracking/offline_tracking'),str(source/'input.txt'),str(config['omega']),str(config['velocity_ff']),str(config.get('acceleration_ff',0)),str(config.get('bandwidth_hz',0)),str(int(unlimited)),str(config.get('terminal_ff_s',0)),str(config.get('startup_ff_s',0)),str(dest/'trace.bin')]
    subprocess.run(args,check=True,capture_output=True)
    result=analyze(source,dest/'trace.bin');result['parameters']=config;result['unlimited_diagnostic_only']=unlimited
    result['input_sha256']=sha(source/'input.txt');result['runner_sha256']=sha(ROOT/'build/joint-tracking/offline_tracking')
    write(dest/'metrics.json',result)
    return result


def lag(t,p,knots,q):
    use=(t>=.15)&(t<knots[-1]+1/30-.05);trials=np.arange(301)*.001
    cost=[float(np.mean((p[use]-np.column_stack([np.interp(t[use]-delay,knots,q[:,j]) for j in range(12)]))**2)) for delay in trials]
    return int(np.argmin(cost))


def analyze(source,trace):
    meta=read(source/'scenario.json');tr=np.load(source/'truth.npz');data=load_trace(trace)
    t=(data[:,0]-meta['origin_ns'])*1e-9;main=data[:,1]==1
    d=data[main];t=t[main];p,v,a=[np.rad2deg(vector(d,k)) for k in ('p','v','a')]
    reference=np.rad2deg(vector(d,'reference'));q,knots=tr['q'],tr['knots'];duration=meta['duration_s']
    moving=(t>=0)&(t<duration);window=(t>=0)&(t<duration+.8);trans=window[1:]&window[:-1]
    jerk=np.diff(a,axis=0)/.004
    zoh=q[np.clip(np.searchsorted(knots,t,side='right')-1,0,len(q)-1)]
    err=errors(p[moving],zoh[moving]);linear=np.column_stack([np.interp(t,knots,q[:,j]) for j in range(12)]);rms=np.array(err['rms_deg']);signals=v[moving];weights=np.hanning(len(signals))
    transformed=np.fft.rfft((signals-signals.mean(axis=0))*weights[:,None],axis=0);freq=np.fft.rfftfreq(len(signals),.004)
    factor=np.full(len(freq),2.);factor[0]=1
    if len(signals)%2==0:factor[-1]=1
    power=np.abs(transformed)**2*factor[:,None]/(len(signals)*np.sum(weights**2));high=np.sqrt(power[freq>=10].sum(axis=0))
    tail=(t>=knots[-1]+.04);endpoint=np.max(np.abs(p-q[-1]),axis=1)
    overshoot=np.maximum((p[tail]-q[-1])*np.sign(q[-1]-q[-2]),0).max(axis=0).tolist() if tail.any() and meta['normal'] else None
    bounds=tr['limits'];pr,vr,ar=[vector(data,k) for k in ('p','v','a')]
    full_jerk=np.rad2deg(np.diff(ar,axis=0))/.004
    limited=bool(np.all(pr>=bounds[:,0]-1e-9) and np.all(pr<=bounds[:,1]+1e-9) and np.all(vr>=bounds[:,2]-1e-9) and np.all(vr<=bounds[:,3]+1e-9) and np.all(ar>=bounds[:,4]-1e-9) and np.all(ar<=bounds[:,5]+1e-9) and np.all(np.abs(full_jerk)<=5000+1e-6))
    result=dict(name=meta['name'],constructed=meta['constructed'],normal=meta['normal'],original_timeline=err,rms_all_axes_deg=float(np.sqrt(np.mean(rms*rms))),
        peak_all_axes_deg=max(err['peak_deg']),original_linear_timeline=errors(p[moving],linear[moving]),delayed_reference_timeline=errors(p[moving],reference[moving]),lag_evaluable=meta['normal'],lag_ms=lag(t,p,knots,q),reference_lag_ms=lag(t,reference,knots,q),
        jerk_rms_deg_s3=np.sqrt(np.mean(jerk[trans]**2,axis=0)).tolist(),jerk_rms_all_axes_deg_s3=float(np.sqrt(np.mean(jerk[trans]**2))),
        high_frequency_velocity_rms_deg_s=high.tolist(),high_frequency_velocity_rms_all_axes_deg_s=float(np.sqrt(np.mean(high**2))),
        jerk_peak_deg_s3=float(np.abs(jerk).max()),acceleration_peak_deg_s2=float(np.abs(a).max()),velocity_peak_deg_s=float(np.abs(v).max()),
        endpoint_overshoot_deg=overshoot,endpoint_overshoot_max_deg=max(overshoot) if overshoot is not None else None,
        settled_s=first_sustained(t,(t>=knots[-1])&(endpoint<=.1)&(np.abs(v).max(axis=1)<=.5)) if meta['normal'] else None,
        counters=dict(reference=int(d[-1,9]),jerk=int(d[-1,10]),acceleration=int(d[-1,11]),velocity=int(d[-1,12])),
        bounds_respected=limited,fault_cycles=int(np.count_nonzero(data[:,2]==6)),last_state=int(data[-1,2]),last_reason=int(data[-1,3]),
        accepted=int(data[-1,6]),rejected=int(data[-1,7]),restarts=int(data[-1,14]),window_samples=int(window.sum()),
        clock_stretch_peak_s=float(np.ptp(d[d[:,2]==2,4]-t[d[:,2]==2])) if np.count_nonzero(d[:,2]==2)>1 else None)
    future=np.maximum(d[:,5]-np.maximum(np.floor(d[:,4]*30),0)-1,0)[d[:,2]==2]
    result['available_future_points_minmax']=[float(future.min()),float(future.max())] if len(future) else None
    if len(q)>=100:
        result['segment_lag_ms']=[dict(start_s=start,lag_ms=lag(t[(t>=start)&(t<start+2)],p[(t>=start)&(t<start+2)],knots,q)) for start in np.arange(0,duration-2,2)]
    return result


PRESETS = {
    'baseline':dict(omega=30,velocity_ff=0,acceleration_ff=0,bandwidth_hz=0),
    'legacy_rough':dict(omega=35,velocity_ff=1,acceleration_ff=1,bandwidth_hz=0),
    'omega35_only':dict(omega=35,velocity_ff=0,acceleration_ff=0,bandwidth_hz=0),
    'direct_partial':dict(omega=30,velocity_ff=.6,acceleration_ff=0,bandwidth_hz=0),
    'band_only':dict(omega=22,velocity_ff=.8,acceleration_ff=0,bandwidth_hz=4),
    'balanced':dict(omega=22,velocity_ff=.8,acceleration_ff=0,bandwidth_hz=4,terminal_ff_s=.04),
    'fast':dict(omega=20,velocity_ff=.9,acceleration_ff=0,bandwidth_hz=4,terminal_ff_s=.02),
    'endpoint':dict(omega=25,velocity_ff=.8,acceleration_ff=0,bandwidth_hz=3,terminal_ff_s=.04),
}


def screen_configs(kind):
    if kind=='coarse':
        return [dict(omega=w,velocity_ff=b,acceleration_ff=0,bandwidth_hz=f) for w,b,f in itertools.product([25,30,35,40,45],[.3,.4,.5,.6,.7,.8],[0,1,2,3,4,5,6,8])]
    if kind=='terminal':
        return [dict(omega=w,velocity_ff=b,acceleration_ff=0,bandwidth_hz=f,terminal_ff_s=t) for (w,b,f),t in itertools.product([(25,.8,3),(30,.8,2),(30,.7,3),(25,.7,4)],[.04,.06,.08,.1,.12,.16,.2,.24])]
    if kind=='fine':
        return [dict(omega=w,velocity_ff=b,acceleration_ff=a,bandwidth_hz=f,terminal_ff_s=t) for w,b,a,f,t in itertools.product([20,22,24,26,28,30],[.7,.8,.9,1],[0,.3],[2,3,4],[.02,.04])]
    return [dict(omega=w,velocity_ff=b,acceleration_ff=0,bandwidth_hz=f,terminal_ff_s=.04,startup_ff_s=t) for (w,b,f),t in itertools.product([(22,.8,4),(22,.85,4),(20,.9,4)],[.06,.1,.14,.18,.22])]


def audit(root):
    checks=[]
    for tag in PRESETS:
        for folder in sorted((root/'inputs').iterdir()):
            m=read(root/'runs'/tag/folder.name/'metrics.json');meta=read(folder/'scenario.json')
            assert m['bounds_respected'] and m['fault_cycles']==0,(tag,folder.name,'motion bounds')
            assert m['clock_stretch_peak_s'] is None or m['clock_stretch_peak_s']<1e-7,(tag,folder.name,'model clock')
            data=load_trace(root/'runs'/tag/folder.name/'trace.bin')
            if meta['normal']:
                assert not np.isin(data[:,2],[4,5,6]).any() or folder.name.startswith('timed_'),(tag,folder.name,'unexpected brake')
                assert m['accepted']==len(np.load(folder/'truth.npz')['q']) and m['settled_s'] is not None,(tag,folder.name,'completion')
                # Recorded runs have a deliberate manual stop well after settling.
                assert not np.isin(data[:,3],[2,3,4,5,6,7,8]).any(),(tag,folder.name,'unexpected stop reason')
            elif folder.name=='stop_restart':
                assert m['restarts']==1 and m['last_state']==5 and m['last_reason']==1 and m['rejected']>0
                assert np.any((data[:,1]==2)&(data[:,2]==3)) and np.any(np.abs(vector(data[data[:,1]==2],'v'))>.01),(tag,'restart must move and hold')
            else:
                assert m['last_state']==5 and m['last_reason'] in (2,3),(tag,folder.name,'gap must brake')
            parity=None
            if tag=='baseline' and (folder/'sdk_expected.npz').exists():
                expected=np.load(folder/'sdk_expected.npz')
                parity={key:float(np.max(np.abs(vector(data,key)-expected[key]))) for key in expected.files}
                assert max(parity.values())==0,(folder.name,parity)
            checks.append(dict(profile=tag,case=folder.name,passed=True,sdk_baseline_max_abs_rad=parity))
    write(root/'audit.json',dict(checks=checks,all_passed=True,controller_started=False,scope='offline core + deterministic receiver model, not SDK transport or motor feedback'))
    return checks


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path);parser.add_argument('--prepare',action='store_true')
    parser.add_argument('--validate',action='store_true');parser.add_argument('--ablations',action='store_true')
    parser.add_argument('--screen',choices=['coarse','terminal','fine','startup']);parser.add_argument('--jobs',type=int,default=3)
    args=parser.parse_args();root=args.output.resolve();root.mkdir(parents=True,exist_ok=True)
    if args.prepare:prepare(root)
    names=sorted(x.name for x in (root/'inputs').iterdir())
    if args.validate:
        write(root/'presets.json',PRESETS)
        tasks=[(tag,name,cfg) for tag,cfg in PRESETS.items() for name in names]
        with ThreadPoolExecutor(args.jobs) as pool:
            for m in pool.map(lambda x:replay(root,x[1],x[2],x[0]),tasks):print('validated',m['name'],flush=True)
        audit(root)
    if args.ablations:
        for tag in ['baseline','balanced']:
            for name in ['timed_raw30','timed_bounded50','constant_velocity']:
                replay(root,name,PRESETS[tag],'unlimited_'+tag,True)
    if args.screen:
        configurations=screen_configs(args.screen);prefix=dict(coarse='screen',terminal='terminal',fine='fine',startup='startup')[args.screen]
        def execute(item):
            i,cfg=item;cases=['timed_raw30','timed_bounded10','timed_bounded50'] if args.screen=='startup' else ['timed_raw30']
            return dict(config=cfg,results=[replay(root,n,cfg,f'{prefix}_{i}') for n in cases])
        with ThreadPoolExecutor(args.jobs) as pool:result=list(pool.map(execute,enumerate(configurations)))
        write(root/(prefix+'_reproducible.json'),result)
        summary=[]
        for i,record in enumerate(result):
            cfg=record['config'];tag=f'{prefix}_{i}'
            if args.screen=='startup':
                summary.append(dict(tag=tag,parameters=cfg,metrics={m['name']:m for m in record['results']}))
            else:
                m=record['results'][0]
                summary.append(dict(tag=tag,**cfg,lag=m['lag_ms'],rms=m['rms_all_axes_deg'],jerk=m['jerk_rms_all_axes_deg_s3'],hf=m['high_frequency_velocity_rms_all_axes_deg_s'],overshoot=m['endpoint_overshoot_max_deg'],settled=m['settled_s'],bounds=m['bounds_respected']))
        write(root/('screen.json' if args.screen=='coarse' else prefix+'_screen.json'),summary)
    if not (args.prepare or args.validate or args.ablations or args.screen):parser.error('choose an action')


if __name__=='__main__':main()
