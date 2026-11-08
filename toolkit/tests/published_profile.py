"""Explicit in-memory site confirmations for simulated-device tests only."""
from copy import deepcopy
from pathlib import Path

from teleop_toolkit.config import load_config, validate_config


def simulated_full_profile(*, legacy_rates=False):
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
    # Legacy simulated sources omit the independent stop-button channel.
    # Dedicated operator-stop tests exercise it with fresh synthetic controls.
    config['control']['operator_stop_buttons'] = False
    config['safety'].update(axes_confirmed=True, emergency_stop_confirmed=True)
    config['control']['fine']['axes_confirmed'] = True
    config['control']['one_shot_restore_config'] = str(toolkit / 'config.normal-restore.yaml')
    if legacy_rates:
        # Filter/input-refresh regressions keep their original rates, independent
        # of the separately tested startup gate and extended-rate profiles.
        rates = dict(max_linear_speed_m_s=.04, max_angular_speed_deg_s=12.,
                     max_joint_velocity_deg_s=16., max_joint_step_deg=.32)
        config['control'].update(speed_experiment=False, verify_stop_before_speedup=False)
        config['safety'].update(rates)
        config['control']['fine'].update(rates, linear_speed_m_s=.04, j6_speed_deg_s=12.,
                                        wait_for_feedback=False)
    return config
