#!/usr/bin/env python3
"""Read-only Indy protocol diagnostic. Run while robot is idle."""
"""Check Class IndyDCP2/IndyDCP3"""
import argparse
import math
import socket
import subprocess
import sys


def probe(ip, port):
    try:
        with socket.create_connection((ip, port), timeout=2):
            return True
    except OSError as exc:
        print('  {}: {}'.format(port, exc))
        return False


def api(ip, name, mode):
    if mode == '2':
        try:
            from neuromeka import IndyDCP2
        except ImportError:
            from indydcp2 import IndyDCP2
        robot = IndyDCP2(ip, name)
        try:
            if not robot.connect():
                raise RuntimeError('connect failed')
            if hasattr(robot, 'set_timeout_sec'):
                robot.set_timeout_sec(3)
            data = robot.get_joint_pos()
            if not isinstance(data, (list, tuple)) or len(data) != 6 or not all(math.isfinite(float(x)) for x in data):
                raise ValueError('Unexpected joint data: {!r}'.format(data))
            print('Joint positions:', data)
        finally:
            robot.disconnect()
    else:
        from neuromeka import IndyDCP3
        robot = IndyDCP3(ip) if mode == '3' else IndyDCP3(ip, index=1)
        data = robot.get_control_data()
        if not isinstance(data, dict) or not data:
            raise ValueError('Unexpected control data: {!r}'.format(data))
        if not any(k in data for k in ('jpos', 'op_state', 'jvel', 'tpos', 'q')):
            raise ValueError('Unrecognized control data: {!r}'.format(data))
        print('Control data:', data)
    print('API_OK', flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('ip')
    p.add_argument('--robot-name', default='NRMK-Indy7')
    p.add_argument('--ports-only', action='store_true')
    p.add_argument('--worker', choices=['2', '3', '3b'], help=argparse.SUPPRESS)
    a = p.parse_args()
    if a.worker:
        try:
            api(a.ip, a.robot_name, a.worker)
        except Exception as exc:
            print('API_ERROR: {}: {}'.format(type(exc).__name__, exc), flush=True)
            return 1
        return 0
    print('Target:', a.ip, '| Python:', sys.version.split()[0], flush=True)
    groups = [('2', [6066]), ('3', [20001, 20004]), ('3b', [30001, 30004])]
    passed = []
    for mode, ports in groups:
        print('\nDCP{} port check'.format(mode), flush=True)
        opened = []
        for port in ports:
            ok = probe(a.ip, port)
            print('  {} {}'.format(port, 'OPEN' if ok else 'UNREACHABLE'), flush=True)
            opened.append(ok)
        if a.ports_only or not any(opened):
            continue
        try:
            r = subprocess.run([sys.executable, __file__, a.ip, '--robot-name', a.robot_name, '--worker', mode], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True, timeout=15)
            print(r.stdout, end='')
            if r.returncode == 0 and 'API_OK' in r.stdout.splitlines():
                passed.append(mode)
        except subprocess.TimeoutExpired:
            print('API_TIMEOUT (15 seconds)')
    print('\n=== RESULT ===')
    if a.ports_only:
        print('Port check only; protocol not confirmed.')
    elif passed:
        print('Confirmed read API:', ', '.join('DCP'+x for x in passed))
    else:
        print('No API confirmed. Check network, controller service, SDK and robot name.')
    return 0 if passed or a.ports_only else 1


if __name__ == '__main__':
    sys.exit(main())
