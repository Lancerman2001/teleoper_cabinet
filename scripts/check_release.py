#!/usr/bin/env python3
"""Audit publishable working-tree files without reading Git credentials/history.

This is a conservative local preflight, not a guarantee that every possible
secret is detectable. Review the staged diff before publishing.
"""
from fnmatch import fnmatchcase
from pathlib import Path, PurePosixPath
import re
import subprocess
import sys

import yaml


ROOT = Path(__file__).resolve().parents[1]
CONFIGS = {
    'config.yaml', 'config.normal-restore.yaml', 'config.full-function.template.yaml',
    'config.gripper-startup-ab.yaml', 'config.recording-d435.yaml',
    'config.full-function.unlimited.yaml', 'config.full-function.60s.yaml',
    'config.wrist-recovery.template.yaml',
}
DOC_PAIRS = {
    'README.md': 'README-ZH.md',
    'CHANGELOG.md': 'CHANGELOG-ZH.md',
    'docs/ENVIRONMENT.md': 'docs/ENVIRONMENT-ZH.md',
    'docs/VALIDATION.md': 'docs/VALIDATION-ZH.md',
    'THIRD_PARTY_NOTICES.md': 'THIRD_PARTY_NOTICES-ZH.md',
    'docs/PREVIEW-1.1.0.md': 'docs/PREVIEW-1.1.0-ZH.md',
    'vr_client/README.md': 'vr_client/README-ZH.md',
}
FILES = {
    'CHANGELOG.md', 'offline_check.sh', 'wrist_recovery_test.sh',
    'tools/offline_check.py', 'vr_client/TeleopHapticsReceiver.cs',
    'docs/PREVIEW-1.1.0.md', 'vr_client/README.md',
    '.env.example', '.gitattributes', '.gitignore', 'README.md', 'THIRD_PARTY_NOTICES.md',
    'requirements.txt', 'teleop.sh', 'full_test.sh', 'gripper_ab.sh', 'record_d435.sh',
    'run_in_env.sh', 'docs/ENVIRONMENT.md', 'docs/VALIDATION.md',
    'teleop_unlimited.sh', 'teleop_60s.sh',
    'notices/XRoboToolkit-Sample-LICENSE.txt', 'scripts/check_release.py',
    'toolkit/tests/fixtures/controller_dh.json',
    'toolkit/tests/fixtures/synthetic_stop_feedback.json',
} | set(DOC_PAIRS.values())
RULES = {
    'private-key material': r'-----BEGIN (?:RSA |EC |OPENSSH )?PRIVATE KEY-----',
    'GitHub token': r'\b(?:gh[pousr]_[A-Za-z0-9]{20,}|github_pat_[A-Za-z0-9_]{20,})\b',
    'AWS access key': r'\b(?:AKIA|ASIA)[A-Z0-9]{16}\b',
    'Slack token': r'\bxox[baprs]-[A-Za-z0-9-]{16,}\b',
    'machine home directory': r'/(?:home|Users)/[^/\s\"\']+/',
    'private IPv4 address': r'\b(?:192\.168\.\d{1,3}\.\d{1,3}|10\.\d{1,3}\.\d{1,3}\.\d{1,3}|172\.(?:1[6-9]|2\d|3[01])\.\d{1,3}\.\d{1,3})\b',
    'recorded session identifier': r'\bsession-\d{8}T\d{6}-[0-9a-f]+\b',
}


def allowed(name):
    if name in FILES:
        return True
    parts = PurePosixPath(name).parts
    return (len(parts) == 3 and parts[:2] in (
                ('toolkit', 'teleop_toolkit'), ('toolkit', 'tests')) and name.endswith('.py')
            or len(parts) == 2 and parts[0] == 'toolkit' and (
                parts[1] in CONFIGS or fnmatchcase(parts[1], 'requirements-*.txt')))


def main():
    names = subprocess.check_output(
        ['git', '-C', str(ROOT), 'ls-files', '--cached', '--others', '--exclude-standard', '-z']
    ).decode().split('\0')
    errors, count, total = [], 0, 0
    for name in sorted(set(filter(None, names))):
        path = ROOT / name
        if path.is_symlink():
            errors.append(f'{name}: symbolic links are not publication payloads')
            continue
        if not path.exists():  # A tracked file scheduled for deletion.
            continue
        if not allowed(name):
            errors.append(f'{name}: not in the publication allowlist')
            continue
        content = path.read_bytes()
        count += 1
        total += len(content)
        if len(content) > 2_000_000 or b'\0' in content:
            errors.append(f'{name}: unexpected binary or large payload')
            continue
        try:
            text = content.decode('utf-8')
        except UnicodeDecodeError:
            errors.append(f'{name}: not UTF-8 text')
            continue
        for label, pattern in RULES.items():
            if re.search(pattern, text):
                errors.append(f'{name}: possible {label}; inspect locally')
        if name in DOC_PAIRS:
            navigation = f'English | [简体中文]({PurePosixPath(DOC_PAIRS[name]).name})'
            body = '\n'.join(line for line in text.splitlines() if line.strip() != navigation)
            if re.search('[\u3400-\u9fff]', body):
                errors.append(f'{name}: keep the default document in English')
    for english, chinese in DOC_PAIRS.items():
        english_path, chinese_path = ROOT / english, ROOT / chinese
        if not english_path.is_file() or not chinese_path.is_file():
            errors.append(f'{english}: missing English/Chinese document pair')
            continue
        english_text, chinese_text = english_path.read_text(), chinese_path.read_text()
        if f'English | [简体中文]({PurePosixPath(chinese).name})' not in english_text:
            errors.append(f'{english}: missing Chinese language link')
        if f'[English]({PurePosixPath(english).name}) | 简体中文' not in chinese_text:
            errors.append(f'{chinese}: missing English language link')
        blocks = r'^```[^\n]*\n(.*?)^```[ \t]*$'
        if re.findall(blocks, english_text, re.M | re.S) != re.findall(blocks, chinese_text, re.M | re.S):
            errors.append(f'{chinese}: command/code blocks differ from the English document')
    for filename in sorted(CONFIGS):
        config = yaml.safe_load((ROOT / 'toolkit' / filename).read_text())
        if config['robot']['ip'] != '192.0.2.1':
            errors.append(f'{filename}: controller address must be a placeholder')
        if any(config['safety'].get(key) is not False
               for key in ('axes_confirmed', 'emergency_stop_confirmed')):
            errors.append(f'{filename}: site confirmations must remain disabled')
        fine = config['control'].get('fine', {})
        if fine.get('enabled') and fine.get('axes_confirmed') is not False:
            errors.append(f'{filename}: fine-axis confirmation must remain disabled')
        serial = config['recording'].get('episodes', {}).get('camera', {}).get('serial')
        if serial is not None:
            errors.append(f'{filename}: camera serial must remain unset')
        if Path(config['recording']['root']).is_absolute():
            errors.append(f'{filename}: recording output must be portable')
        haptics = config['control'].get('haptics', {})
        if haptics and (haptics.get('enabled') is not False or
                        haptics.get('receiver_confirmed') is not False or
                        haptics.get('device_id') != ''):
            errors.append(f'{filename}: haptics must remain disabled and unconfigured')
        wrist = config['control'].get('wrist_recovery', {})
        if wrist.get('enabled') and filename != 'config.wrist-recovery.template.yaml':
            errors.append(f'{filename}: wrist recovery belongs only in the separate experiment')
        restore = config['control'].get('one_shot_restore_config')
        if restore and (Path(restore).is_absolute() or not restore.endswith('.local.yaml')):
            errors.append(f'{filename}: recovery path must name a local relative profile')
    if errors:
        print('\n'.join(errors), file=sys.stderr)
        return 1
    print(f'Publication preflight passed: {count} text files, {total} bytes.')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
