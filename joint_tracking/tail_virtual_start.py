"""Start only the prepared all-virtual tail prototype; occupied ports abort."""
import argparse
import json
import os
from pathlib import Path
import socket
from prepare import ROOT, validate


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--run', action='store_true')
    args = parser.parse_args()
    runtime = ROOT/'build/tail-design/virtual-runtime'
    library = ROOT/'build/tail-design/sdk/libtail_trial.so'
    if not library.is_file():
        raise RuntimeError('tail prototype library has not been built')
    # validate checks every slave, 4ms, axis mapping, resources, and XML ports.
    ports = validate(runtime/'kaanh.xml')
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        probe.bind(('0.0.0.0', 10000))
    print(json.dumps(dict(all_virtual=True, runtime=str(runtime), ports=ports,
                         library=str(library), run=args.run)), flush=True)
    if args.run:
        env = dict(os.environ, LD_PRELOAD=str(library)+':'+str(ROOT/'startup_login/libkaanh_startup_login.so'),
                   KAANH_STARTUP_AUTO_LOGIN='1', TIMED_AJ_RECORD_DIR=str(runtime/'log/tail-trial'),
                   TIMED_AJ_BIND_ADDRESS='127.0.0.1', TIMED_AJ_UDP_PORT='10000')
        Path(env['TIMED_AJ_RECORD_DIR']).mkdir(exist_ok=True)
        os.chdir(runtime)
        os.execve(ROOT/'kaanhbin.sdk-2.5.10.6', [str(ROOT/'kaanhbin.sdk-2.5.10.6')], env)


if __name__=='__main__':
    main()
