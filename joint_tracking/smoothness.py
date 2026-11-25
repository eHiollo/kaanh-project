"""Software-command smoothness on a fixed, unshifted observation window."""
import json
from pathlib import Path
import numpy as np


def evaluate(folder):
    folder=Path(folder);run=json.loads((folder/'run.json').read_text());metrics=json.loads((folder/'metrics.json').read_text())
    rec=folder.parent/run['recording_directory'];data=np.genfromtxt(rec/'stream_1_cycles.csv',delimiter=',',names=True)
    t=(data['monotonic_ns']-run['origin_monotonic_ns'])*1e-9
    column=lambda prefix:np.rad2deg(np.column_stack([data[prefix+str(j)] for j in range(12)]))
    p,v,a=[column(prefix) for prefix in ('target','velocity','acceleration')]
    tr=np.load(folder/'trajectory.npz');q,knots=tr['q'],tr['knots']
    window=(t>=0)&(t<run['duration_s']+.8);transition=window[1:]&window[:-1]
    jerk=np.diff(a,axis=0)/.004;da=np.diff(a,axis=0)
    moving=(t>=0)&(t<run['duration_s']);signals=v[moving];weights=np.hanning(len(signals))
    transformed=np.fft.rfft((signals-signals.mean(axis=0))*weights[:,None],axis=0)
    frequencies=np.fft.rfftfreq(len(signals),.004);factor=np.full(len(frequencies),2.);factor[0]=1
    if len(signals)%2==0:factor[-1]=1
    power=np.abs(transformed)**2*factor[:,None]/(len(signals)*np.sum(weights**2))
    high=np.sqrt(power[frequencies>=10].sum(axis=0))
    tail=(t>=knots[-1]+run['delay_s'])&window
    direction=np.sign(q[-1]-q[-2]);reverse=np.maximum(-np.diff(p,axis=0)*direction,0)
    reverse=reverse[tail[1:]&tail[:-1]].sum(axis=0)
    # Positive lag means motor commands follow earlier model positions. This
    # diagnostic never shifts the error metric or changes the plotted clock.
    evaluation=(t>=.15)&(t<run['duration_s']-.05)
    trials=np.arange(0,.301,.001);cost=[]
    for lag in trials:
        reference=np.column_stack([np.interp(t[evaluation]-lag,knots,q[:,j]) for j in range(12)])
        cost.append(float(np.mean((p[evaluation]-reference)**2)))
    rms=np.asarray(metrics['original_timeline_unshifted']['rms_deg'])
    return dict(window_end_s=run['duration_s']+.8,window_samples=int(window.sum()),
        window_coverage_s=float(t[window][-1]-t[window][0]),
        jerk_rms_deg_s3=np.sqrt(np.mean(jerk[transition]**2,axis=0)).tolist(),
        jerk_rms_all_axes_deg_s3=float(np.sqrt(np.mean(jerk[transition]**2))),
        jerk_peak_deg_s3=float(np.abs(jerk[transition]).max()),
        acceleration_total_variation_deg_s2=np.abs(da[transition]).sum(axis=0).tolist(),
        acceleration_total_variation_mean_deg_s2=float(np.abs(da[transition]).sum(axis=0).mean()),
        velocity_above_10hz_rms_deg_s=high.tolist(),velocity_above_10hz_rms_all_axes_deg_s=float(np.sqrt(np.mean(high**2))),
        reverse_travel_after_reference_end_deg=reverse.tolist(),reverse_travel_peak_deg=float(reverse.max()),
        endpoint_overshoot_deg=metrics['endpoint_overshoot_deg'],
        original_timeline_rms_all_axes_deg=float(np.sqrt(np.mean(rms**2))),
        lag_estimate_ms=int(round(trials[int(np.argmin(cost))]*1000)),
        lag_note='diagnostic fit to linear original knots; no acceptance error or plot is shifted',
        settled_s=metrics['completion']['0.1']['settled_s'],
        note='250Hz software motor commands; FFT is diagnostic and does not measure mechanical vibration')
