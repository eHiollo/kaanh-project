"""Compare completed onboard hardware replays on their original clock; no plots."""
import argparse
import json
from pathlib import Path
import numpy as np

JOINTS = [7, 8, 9, 10, 11, 12, 0, 1, 2, 3, 4, 5]
PROFILES = {30: 'baseline', 25: 'A', 22: 'B', 20: 'C'}


def vectors(data, prefix):
    return np.rad2deg(np.column_stack([data[f'{prefix}{i}'] for i in range(12)]))


def compare(directory):
    expected = np.load(Path(__file__).parent/'data/model_action_sample/actions_full.npy')[:, JOINTS]
    results = []
    for path in sorted(directory.glob('stream_*_status.json'), key=lambda p: int(p.name.split('_')[1])):
        status = json.loads(path.read_text())
        if status['input_source'] != 'sample30':
            continue  # Return-to-init motions have different inputs and caps.
        prefix = path.name.removesuffix('_status.json')
        c = np.genfromtxt(directory/f'{prefix}_cycles.csv', delimiter=',', names=True)
        e = np.genfromtxt(directory/f'{prefix}_events.csv', delimiter=',', names=True)
        assert status['received'] == status['consumed'] == len(e) == 30
        assert not any(status[k] for k in ['reason', 'ret_code', 'overflow', 'duplicates', 'rejected', 'active'])
        assert status['feedback_source'] == 'real' and not any(status['virtual_axes'])
        np.testing.assert_array_equal(e['index'], np.arange(30))
        np.testing.assert_array_equal(e['accepted'], np.ones(30))
        np.testing.assert_allclose(vectors(e, 'pos'), np.rad2deg(expected), atol=1e-12, rtol=0)
        t = (c['monotonic_ns']-e['monotonic_ns'][0])*1e-9
        assert t[0] == 0 and t[-1] >= 1.5 and np.all((np.diff(t)>0)&(np.diff(t)<.006))
        assert np.all(np.diff(c['count']) == 1) and not np.any(c['reason'])
        knots = (e['monotonic_ns']-e['monotonic_ns'][0])*1e-9
        np.testing.assert_allclose(knots, np.arange(30)/30, atol=2e-9, rtol=0)
        q = vectors(e, 'pos')
        signals = {k: vectors(c, k) for k in ['target', 'actual_feedback', 'velocity', 'acceleration']}
        assert all(np.isfinite(x).all() for x in signals.values())  # Never zero-fill feedback.
        moving = (t>=0)&(t<1)
        ref = q[np.clip(np.searchsorted(knots, t[moving], side='right')-1, 0, 29)]
        record = dict(stream_id=status['stream_id'], profile=PROFILES[status['parameters']['omega']],
                      parameters=status['parameters'], feedback_validated_by_production_recorder=False,
                      cycle_dt_ms_minmax=(1000*np.array([np.diff(t).min(), np.diff(t).max()])).tolist(),
                      injection_lateness_ms_max=float(np.max(e['end_ns']-e['monotonic_ns'])*1e-6),
                      cycle_cost_us_max=float(c['cost_ns'].max()*1e-3), command_finished_s=float(t[-1]),
                      constraint_cycles=status['constraint_cycles'], queue_depth_max=int(c['queue_depth'].max()))
        for name in ['target', 'actual_feedback']:
            x = signals[name];err = x[moving]-ref
            mask = (t>=.15)&(t<.95)
            costs = [np.mean((x[mask]-np.column_stack([np.interp(t[mask]-lag, knots, q[:,j]) for j in range(12)]))**2)
                     for lag in np.arange(301)*.001]
            good = (t>=knots[-1])&(np.max(np.abs(x-q[-1]), axis=1)<=.1)
            settled = None
            for i in np.flatnonzero(good):
                end = np.searchsorted(t, t[i]+.04)
                if end<len(t) and good[i:].all():
                    settled = float(t[i]);break
            record[name] = dict(rms_deg=float(np.sqrt(np.mean(err**2))), peak_deg=float(np.abs(err).max()),
                per_axis_rms_deg=np.sqrt(np.mean(err**2, axis=0)).tolist(),
                per_axis_peak_deg=np.abs(err).max(axis=0).tolist(), lag_ms_diagnostic=int(np.argmin(costs)),
                endpoint_direction_overshoot_deg=float(np.maximum((x[t>=knots[-1]]-q[-1])*np.sign(q[-1]-q[-2]), 0).max()),
                position_within_0_1_deg_until_record_end_s=settled)
        # Command smoothness only: encoder position is not a measured velocity/jerk channel.
        a = signals['acceleration'][:375];jerk = np.diff(a, axis=0)/.004
        v = signals['velocity'][moving];w = np.hanning(len(v));f = np.fft.rfftfreq(len(v), .004)
        power = np.abs(np.fft.rfft((v-v.mean(axis=0))*w[:,None], axis=0))**2
        factor = np.full(len(f), 2.);factor[0] = 1
        if len(v)%2 == 0:factor[-1] = 1
        record.update(command_jerk_rms_deg_s3=float(np.sqrt(np.mean(jerk**2))),
                      command_jerk_peak_deg_s3=float(np.abs(np.diff(signals['acceleration'], axis=0)/.004).max()),
                      command_acceleration_peak_deg_s2=float(np.abs(signals['acceleration']).max()),
                      command_velocity_peak_deg_s=float(np.abs(signals['velocity']).max()),
                      command_hf_ge_10_hz_velocity_rms_deg_s=float(np.sqrt(np.mean(np.sum(power[f>=10]*factor[f>=10,None], axis=0)/(len(v)*np.sum(w**2))))))
        assert record['command_jerk_peak_deg_s3']<=5000+1e-6
        assert record['command_acceleration_peak_deg_s2']<=225+1e-6
        results.append(record)
    return results


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('records', type=Path);parser.add_argument('output', type=Path)
    args = parser.parse_args();records = compare(args.records)
    args.output.write_text(json.dumps(dict(error_window_s=[0,1], jerk_window_first_cycles=375,
        lag_fit_window_s=[.15,.95], lag_is_diagnostic_only=True, records=records), ensure_ascii=False, indent=2)+'\n')
    for r in records:
        f = r['actual_feedback']
        print(r['profile'], r['stream_id'], 'raw RMS°', round(f['rms_deg'],4), 'lag ms', f['lag_ms_diagnostic'],
              'overshoot°', round(f['endpoint_direction_overshoot_deg'],4), 'position settled s', round(f['position_within_0_1_deg_until_record_end_s'],4))
