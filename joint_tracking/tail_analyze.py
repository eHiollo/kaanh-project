"""Same-arrival-time offline replay; never contacts the controller.

Prepare once with --source-log DIR, then replay the saved replay_input.npz.
Positions/limits are evaluated on recorded wall time; no curve alignment.
"""
import argparse
import hashlib
import json
import subprocess
from pathlib import Path
import numpy as np


def prepare(source, directory):
    events = np.genfromtxt(source/'stream_1_events.csv', delimiter=',', names=True)
    cycles = np.genfromtxt(source/'stream_1_cycles.csv', delimiter=',', names=True)
    origin = events['monotonic_ns'][0]
    initial = [cycles[f'target{j}'][0]-cycles[f'acceleration{j}'][0]*.004**2/6 for j in range(12)]
    np.savez_compressed(directory/'replay_input.npz',
                        event_times=(events['monotonic_ns']-origin)*1e-9,
                        cycle_times=(cycles['monotonic_ns']-origin)*1e-9,
                        positions=np.column_stack([events[f'pos{j}'] for j in range(12)]), initial=initial)
    hashes = {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
              for p in sorted(source.glob('stream_1_*'))}
    (directory/'source_fingerprints.json').write_text(json.dumps(dict(
        source=str(source), sha256=hashes, source_kind='recorded real-axis UDP inputs',
        feedback_validity='raw actualPos, not certified by production PDO recorder'), indent=2)+'\n')
    return np.column_stack([cycles[f'target{j}'] for j in range(12)])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--directory', type=Path, default=Path('joint_tracking/results/tail-20261125'))
    parser.add_argument('--source-log', type=Path)
    args = parser.parse_args()
    d = args.directory
    d.mkdir(parents=True, exist_ok=True)
    live = prepare(args.source_log, d) if args.source_log else None
    src = np.load(d/'replay_input.npz')
    et, ct, q, initial = (src[k] for k in ('event_times','cycle_times','positions','initial'))
    with (d/'input.txt').open('w') as f:
        f.write(f'{len(et)} {len(ct)}\n')
        np.savetxt(f, initial[None, :], fmt='%.17g')
        np.savetxt(f, np.column_stack([et,q]), fmt='%.17g')
        np.savetxt(f, ct, fmt='%.17g')
    rows = []
    for name, buffer in [('A40', .04), ('A0', 0)]:
        output = d/f'{name}.csv'
        subprocess.run(['build/joint-tracking/tail_replay', str(d/'input.txt'), str(buffer), str(output)], check=True)
        a = np.genfromtxt(output, delimiter=',', names=True)
        t = a['t']
        pos, vel, acc = (np.rad2deg(np.column_stack([a[f'{prefix}{j}'] for j in range(12)])) for prefix in ('p','v','a'))
        tails, overs, returns, drifts, unsettled = [], [], [], [], 0
        for k in range(19, len(et), 20):
            stop = et[k+1] if k+1<len(et) else t[-1]
            ix = np.flatnonzero((t>=et[k]) & (t<stop))
            x, v, dest = pos[ix], vel[ix], np.rad2deg(q[k])
            near = (np.max(abs(x-dest),axis=1)<=.1) & (np.max(abs(v),axis=1)<=.5)
            bad = np.flatnonzero(~near)
            first = bad[-1]+1 if len(bad) else 0
            if first<len(ix):
                tails.append((t[ix[first]]-et[k])*1000)
            else:
                unsettled += 1
            direction = np.sign(q[k]-q[max(0,k-3)])
            overs.append(np.max(np.maximum((x-dest)*direction,0)))
            returns.append(np.max((np.sum(abs(np.diff(x,axis=0)),axis=0)-abs(x[-1]-x[0]))/2))
            drifts.append(np.max(abs(x[min(len(x)-1,np.searchsorted(t[ix],et[k]+.1))]-x[0])))
        original = np.rad2deg(q[np.maximum(0,np.searchsorted(et,t,side='right')-1)])
        error = pos-original
        row = dict(profile=name, buffer_s=buffer, blocks=len(overs),
                   settle_ms_p50_among_settled=float(np.median(tails)) if tails else None,
                   settle_ms_p95_among_settled=float(np.percentile(tails,95)) if tails else None,
                   unsettled_at_next_block=unsettled,
                   overshoot_deg_p95=float(np.percentile(overs,95)), overshoot_deg_max=float(max(overs)),
                   return_deg_p95=float(np.percentile(returns,95)),
                   drift_first100ms_deg_p95=float(np.percentile(drifts,95)),
                   rms_original_deg=float(np.sqrt(np.mean(error**2))),
                   axis_rms_original_deg=np.sqrt(np.mean(error**2,axis=0)).tolist(),
                   axis_peak_original_deg=np.max(abs(error),axis=0).tolist(),
                   jerk_rms_deg_s3=float(np.sqrt(np.mean((np.diff(acc,axis=0)/.004)**2))),
                   max_velocity_deg_s=float(np.max(abs(vel))),
                   max_acceleration_deg_s2=float(np.max(abs(acc))),
                   max_jerk_deg_s3=float(np.max(abs(np.diff(acc,axis=0)/.004))))
        if name=='A40' and live is not None:
            row['max_live_command_difference_deg'] = float(np.max(abs(pos-np.rad2deg(live))))
        rows.append(row)
        print(json.dumps(row), flush=True)
    (d/'metrics.json').write_text(json.dumps(rows,indent=2,ensure_ascii=False)+'\n')


if __name__=='__main__':
    main()
