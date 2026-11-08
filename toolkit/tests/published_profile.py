"""Explicit in-memory site confirmations for simulated-device tests only."""
from copy import deepcopy
from pathlib import Path

from teleop_toolkit.config import load_config, validate_config


def simulated_full_profile():
    toolkit = Path(__file__).resolve().parents[1]
    template = load_config(toolkit / 'config.full-function.template.yaml')
    assert template['safety']['axes_confirmed'] is False
    assert template['safety']['emergency_stop_confirmed'] is False
    assert template['control']['fine']['axes_confirmed'] is False
    try:
        validate_config(template, motion=True)
    except ValueError:
        pass
    else:
        raise AssertionError('Published template unexpectedly authorizes motion')
    config = deepcopy(template)
    config['safety'].update(axes_confirmed=True, emergency_stop_confirmed=True)
    config['control']['fine']['axes_confirmed'] = True
    config['control']['one_shot_restore_config'] = str(toolkit / 'config.normal-restore.yaml')
    return config
