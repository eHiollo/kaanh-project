"""Exercise the operator's EE init/test commands in the isolated virtual SDK."""
import json
from pathlib import Path
from replay import Session
from capture_virtual import wait_plan
from prepare import ROOT, sha


def run(output):
    output = Path(output)
    session = None
    result = dict(kind='isolated virtual SDK EE built-in commands',
                  real_robot_commands=False, runs=[])
    try:
        session = Session(output, timed=True)
        adapter = session.client.command('jt_status')
        result['adapter'] = adapter
        status = session.client.command('taj_status')
        if status['feedback_source'] != 'virtual' or not all(status['virtual_axes']):
            raise RuntimeError('refuse unless all axes are virtual')
        if adapter.get('jt_virtual_bus_requests', 0) < 1 or adapter.get('jt_virtual_kernel_denials') != 0:
            raise RuntimeError('virtual bus adapter missing')
        # Faster initial placement only in this all-virtual test, then verify operator defaults.
        result['initial_placement'] = wait_plan(session.client,
            'timed_ee_init --speed=30 --acceleration=100 --jerk=2000', 90)
        for repeat in range(2):
            if repeat:
                init = wait_plan(session.client, 'timed_ee_init', 90)
                if init['input_source'] != 'init':
                    raise RuntimeError('EE init did not run the joint return trajectory')
                result['default_init'] = init
            status = wait_plan(session.client, 'timed_ee_test', 10)
            ee = session.client.command('tee_status')
            ee = ee.get('last_execution', ee)
            if status['input_source'] != 'sample30_ee_fk_ik' or status['control_space'] != 'ee':
                raise RuntimeError('built-in test did not use EE production engine')
            if status['received'] != 30 or status['consumed'] != 30 or status['rejected']:
                raise RuntimeError('EE test must consume exactly thirty points once')
            if any(x > .002 for x in ee['endpoint_position_error_m']):
                raise RuntimeError('EE endpoint outside 2mm tolerance')
            if any(x > .003490658504 for x in ee['endpoint_orientation_error_rad']):
                raise RuntimeError('EE orientation outside 0.2 degree tolerance')
            result['runs'].append(dict(repeat=repeat, status=ee))
        result.update(passed=True, runtime=str(session.runtime),
                      library_sha256=sha(ROOT/'build/joint-tracking/libtimed_aj_plan.so'))
    finally:
        if session:
            session.close()
            result['controller_returncode'] = session.process.returncode
        output.mkdir(parents=True, exist_ok=True)
        (output/'ee_builtin_virtual.json').write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n')
    if result['controller_returncode'] != 0:
        raise RuntimeError('virtual SDK did not exit normally')
    print(json.dumps(dict(passed=True, output=str(output)), ensure_ascii=False))
