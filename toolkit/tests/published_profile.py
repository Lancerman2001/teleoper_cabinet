"""In-memory site confirmations for synthetic-device tests on this workstation."""
from copy import deepcopy
from pathlib import Path

from teleop_toolkit.config import load_config, validate_config


def simulated_full_profile(*, legacy_rates=False, initialization=False):
    toolkit = Path(__file__).resolve().parents[1]
    template = load_config(toolkit / 'config.full-function.template.yaml')
    config = deepcopy(template)
    config['safety'].update(axes_confirmed=True, emergency_stop_confirmed=True)
    config['control']['fine']['axes_confirmed'] = True
    config['control']['one_shot_restore_config'] = str(toolkit / 'config.normal-restore.yaml')
    # Legacy control-loop fixtures inspect every tick, including idle diagnostics.
    # Manual expert-data windows are exercised separately with this policy on.
    config['recording']['episodes']['states_only_while_recording'] = False
    if not initialization:
        # These legacy loop fixtures exercise teleoperation after preparation.
        # Dedicated initialization tests exercise the automatic MoveJ/prewarm.
        config['control']['initial_position']['enabled'] = False
        config['recording']['episodes']['prewarm'] = False
    if legacy_rates:
        # Filter/input-refresh regressions keep their original rates, independent
        # of the separately tested startup gate and extended-rate profiles.
        rates = dict(max_linear_speed_m_s=.04, max_angular_speed_deg_s=12.,
                     max_joint_velocity_deg_s=16., max_joint_step_deg=.32)
        config['control'].update(speed_experiment=False, verify_stop_before_speedup=False)
        config['safety'].update(rates)
        config['control']['fine'].update(rates, linear_speed_m_s=.04, j6_speed_deg_s=12.,
                                        max_position_lead_m=.005, max_orientation_lead_deg=3.,
                                        wait_for_feedback=False)
    return config
