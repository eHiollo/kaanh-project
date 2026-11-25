"""30 Hz model timeline and selected-only C² cubic input construction."""
import json
from pathlib import Path
import numpy as np
from scipy.interpolate import CubicSpline
from prepare import DATA

JOINTS = [*range(7, 13), *range(6)]  # SDK tg1: right ee0 then left ee1


def load():
    actions = np.load(DATA / 'actions_executed.npy', allow_pickle=False)
    wire = np.load(DATA / 'wire_targets_60hz.npy', allow_pickle=False)
    initial = np.load(DATA / 'initial_state.npy', allow_pickle=False)
    full = np.load(DATA / 'actions_full.npy', allow_pickle=False)
    events = [json.loads(line) for line in (DATA / 'source_cycle_events.jsonl').read_text().splitlines()]
    assert actions.shape == (20, 14) and full.shape == (30, 14) and initial.shape == (14,)
    assert np.array_equal(wire, np.repeat(actions, 2, axis=0))
    assert np.array_equal(full[:20], actions)
    assert np.isfinite(actions).all() and np.isfinite(initial).all()
    return actions, initial, events


def build(mode='raw30', hz=30, blocks=1, block_pattern='translated'):
    actions, initial, events = load()
    q = np.rad2deg(actions[:, JOINTS])
    if blocks > 1:
        if block_pattern=='translated':
            delta = q[-1] - q[0] + q[-1] - q[-2]
            q = np.concatenate([q + i * delta for i in range(blocks)])
        elif block_pattern=='bounded_sine':
            # A bounded synthetic duration test, not repeated model output.
            # Continuous p/v/a across nominal 20-point block boundaries.
            phase=np.arange(blocks*20)*np.pi/20
            q=q[0]+np.sin(phase)[:,None]*(q[-1]-q[0])
        else:
            raise ValueError(block_pattern)
    knots = np.arange(len(q)) / 30
    spline = CubicSpline(knots, q, bc_type='natural', axis=0)
    duration = len(q) / 30
    if mode == 'historical':
        if blocks != 1:
            raise ValueError('historical replay has exactly one recorded block')
        sent = [x for x in events if x['event'] == 'sent']
        origin = next(x['started_s'] for x in events if x['event'] == 'execution_start')
        times = np.array([x['udp_send_started_s'] - origin for x in sent])
        positions = np.repeat(q, 2, axis=0)
    elif mode == 'repeat60':
        times = np.arange(len(q)*2) / 60
        positions = np.repeat(q, 2, axis=0)
    elif mode == 'raw30':
        times, positions = knots.copy(), q.copy()
    elif mode == 'spline':
        times = np.arange(int(np.ceil(duration*hz))) / hz
        # Add an exact endpoint to avoid never transmitting the final model point.
        times = np.unique(np.r_[times, knots[-1]])
        positions = spline(np.minimum(times, knots[-1]))
        positions[times >= knots[-1]] = q[-1]
    else:
        raise ValueError(mode)
    return dict(mode=mode, hz=hz, blocks=blocks, constructed=blocks>1,block_pattern=block_pattern,
                duration=duration, knots=knots, q=q, times=times, positions=positions,
                initial=np.rad2deg(initial[JOINTS]), spline=spline,
                # Grippers retained as association data, never transmitted.
                grippers=actions[:, [6,13]], lookahead_selected_points=len(q),
                unselected_prediction_points_sent=0)
