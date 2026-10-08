#!/usr/bin/env python3
"""
Open or close the dynamic gate in a running simulation
(launch_sim.launch.py with the default gamefield_dynamic_gate.world).

  python3 gate.py open     # remove the gate model
  python3 gate.py close    # spawn it back
  python3 gate.py status
"""

import os
import subprocess
import sys

WORLD = 'gamefield'
NAME = 'dynamic_gate'


def gz_service(service, reqtype, reptype, req):
    r = subprocess.run(['gz', 'service', '-s', f'/world/{WORLD}/{service}', '--reqtype', reqtype,
                        '--reptype', reptype, '--timeout', '3000', '--req', req],
                       capture_output=True, text=True)
    return r.stdout.strip() + r.stderr.strip()


def is_closed():
    r = subprocess.run(['gz', 'model', '--list'], capture_output=True, text=True)
    return f'- {NAME}' in r.stdout


def model_sdf():
    try:
        from ament_index_python.packages import get_package_share_directory
        base = get_package_share_directory('bringup')
    except Exception:
        base = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
    return os.path.join(base, 'worlds', 'models', NAME, 'model.sdf')


def main():
    cmd = sys.argv[1] if len(sys.argv) > 1 else 'status'
    if cmd == 'open':
        if is_closed():
            print(gz_service('remove', 'gz.msgs.Entity', 'gz.msgs.Boolean',
                             f'name: "{NAME}" type: MODEL'))
    elif cmd == 'close':
        if not is_closed():
            print(gz_service('create', 'gz.msgs.EntityFactory', 'gz.msgs.Boolean',
                             f'sdf_filename: "{model_sdf()}" name: "{NAME}"'))
    elif cmd != 'status':
        sys.exit(__doc__)
    print('gate is', 'CLOSED' if is_closed() else 'OPEN')


if __name__ == '__main__':
    main()
