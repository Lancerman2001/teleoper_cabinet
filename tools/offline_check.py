"""Run synthetic checks while forbidding physical robot and XR connections.

Spawned synthetic workers install the same guards. Reports are written outside
the source tree; published configuration confirmations are never changed.
"""
from pathlib import Path
import argparse
import contextlib
import hashlib
import json
import socket
import sys
import tempfile
import unittest
from unittest.mock import patch


_guards = contextlib.ExitStack()
_connect = socket.socket.connect
FEATURE_TESTS = (
    'test_operator_stop', 'test_operator_input', 'test_operator_stop_runtime',
    'test_operator_startup', 'test_wrist_recovery', 'test_wrist_runtime',
    'test_haptics',
)


def _local_only(sock, address):
    if sock.family == socket.AF_UNIX:
        return _connect(sock, address)
    raise AssertionError('Offline check forbids physical/network connections')


def install_guards():
    _guards.enter_context(patch(
        'Robotic_Arm.rm_robot_interface.RoboticArm.rm_create_robot_arm',
        side_effect=AssertionError('Offline check forbids real robot connection')))
    _guards.enter_context(patch('xrobotoolkit_sdk.init',
        side_effect=AssertionError('Offline check forbids real headset initialization')))
    _guards.enter_context(patch.object(socket.socket, 'connect', _local_only))


def fingerprint(root):
    return {str(p.relative_to(root)): hashlib.sha256(p.read_bytes()).hexdigest()
            for p in sorted(root.rglob('*')) if p.is_file()}


def main():
    parser = argparse.ArgumentParser(
        description='Synthetic devices only; real robot/XR connections are forbidden.')
    parser.add_argument('--features-only', action='store_true',
                        help='Run only the preview feature tests instead of the full suite')
    parser.add_argument('--rollback-root', type=Path,
                        help='Check an existing backup without modifying its files')
    args = parser.parse_args()
    if args.features_only and args.rollback_root:
        parser.error('--features-only and --rollback-root cannot be combined')
    root = (args.rollback_root.expanduser().resolve() if args.rollback_root
            else Path(__file__).resolve().parents[1])
    if not (root / 'toolkit/teleop_toolkit/config.py').is_file():
        parser.error('Selected source tree does not contain toolkit/teleop_toolkit')
    sys.path[:0] = [str(root / p) for p in
                   ('toolkit', 'toolkit/.deps', 'toolkit/tests')]
    install_guards()
    print('Offline check: real robot/XR initialization and network connections forbidden.',
          flush=True)
    state_parent = Path.home() / '.local/state'
    state_parent.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix='teleop-offline-check-', dir=state_parent))
    before = fingerprint(root) if args.rollback_root else None
    import yaml
    from teleop_toolkit.config import load_config
    from teleop_toolkit.runtime import run_demo
    from teleop_toolkit.trial_launcher import prepare_full_function_profile
    checks = []
    with tempfile.TemporaryDirectory(prefix='teleop-offline-synthetic-') as temporary:
        temporary = Path(temporary)
        for dry in (False, True):
            result = run_demo(load_config(), steps=240, dry_run=dry,
                output=temporary / ('dry' if dry else 'virtual-motion'))
            assert result['simulation'] is True
            if dry:
                assert all(result[k] == 0 for k in ('arm_tx', 'gripper_tx', 'stop_tx'))
            checks.append(dict(check='dry-demo' if dry else 'virtual-motion-demo',
                rows=result['rows'], virtual_arm_targets=result['arm_tx'],
                physical_actuator_calls=0))
        restore = temporary / 'config.normal-restore.local.yaml'
        restore.write_bytes((root / 'toolkit/config.normal-restore.yaml').read_bytes())
        for name in ('config.full-function.template.yaml',
                     'config.full-function.unlimited.yaml',
                     'config.full-function.60s.yaml',
                     'config.wrist-recovery.template.yaml'):
            source = root / 'toolkit' / name
            if not source.is_file():
                continue
            config = yaml.safe_load(source.read_text())
            # Temporary simulated authority only; source templates remain unchanged.
            config['robot']['ip'] = '192.0.2.1'
            config['safety'].update(axes_confirmed=True, emergency_stop_confirmed=True)
            config['control']['fine']['axes_confirmed'] = True
            config['control']['one_shot_restore_config'] = str(restore)
            config['recording']['root'] = str(temporary / 'synthetic-data')
            synthetic = temporary / name
            synthetic.write_text(yaml.safe_dump(config, allow_unicode=True, sort_keys=False))
            profile = prepare_full_function_profile(synthetic, temporary / 'profiles')
            assert profile.is_file()
            checks.append(dict(check=name, prepared=True, synthetic_confirmation_only=True))
    loader = unittest.TestLoader()
    if args.features_only:
        suite = unittest.TestSuite(loader.loadTestsFromName(name) for name in FEATURE_TESTS)
    else:
        suite = loader.discover(str(root / 'toolkit/tests'))
    with (out / 'tests.log').open('w') as stream:
        result = unittest.TextTestRunner(stream=stream, verbosity=1).run(suite)
    unchanged = before == fingerprint(root) if args.rollback_root else None
    report = dict(root=str(root), hardware_connected=False, physical_actuator_calls=0,
        physical_connections_forbidden=True, simulation_checks=checks,
        tests_run=result.testsRun, tests_passed=result.wasSuccessful(),
        failures=len(result.failures), errors=len(result.errors),
        rollback_files_unchanged=unchanged, report_directory=str(out))
    (out / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2), flush=True)
    if not result.wasSuccessful():
        print((out / 'tests.log').read_text()[-16000:])
    return 0 if result.wasSuccessful() and unchanged is not False else 1


if __name__ == '__mp_main__':
    install_guards()
elif __name__ == '__main__':
    raise SystemExit(main())
