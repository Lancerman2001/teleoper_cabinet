"""Fresh one-shot launch preparation; no device SDK is initialized."""
from copy import deepcopy
import fcntl
import io
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import yaml

from teleop_toolkit.config import load_config, validate_config
from teleop_toolkit import trial_launcher


class TrialLauncherTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.normal = self.root / 'normal.yaml'
        base = deepcopy(load_config())
        base.pop('_config_path', None)
        self.normal.write_text(yaml.safe_dump(base))
        self.normal_before = self.normal.read_bytes()
        config = deepcopy(base)
        config['robot']['stop_mode'] = 'quick'
        config['control'].update(arm_enabled=True, gripper_enabled=True,
            trial_mode=True, one_shot_free_workspace=True, motion_budget_s=60,
            verify_grip_stop=True, one_shot_speedup_trial=False,
            one_shot_restore_config=str(self.normal))
        config['control']['fine'] = dict(enabled=True, axes_confirmed=True)
        config['safety'].update(axes_confirmed=True, emergency_stop_confirmed=True,
            max_linear_speed_m_s=.02, max_angular_speed_deg_s=6,
            max_joint_velocity_deg_s=8, max_joint_step_deg=.16,
            intent_policy='bounded', command_workspace_margin_m=0,
            workspace={axis: dict(min=None, max=None) for axis in 'xyz'})
        config['recording']['root'] = 'datasets'
        config['recording']['episodes'] = dict(enabled=True, input_platform='pico4u', mode='rgb')
        self.template = self.root / 'template.yaml'
        self.template.write_text(yaml.safe_dump(config))
        self.output = self.root / 'runs'

    def prepare(self):
        return trial_launcher.prepare_full_function_profile(self.template, self.output)

    def argv(self, *extra):
        return ['--template', str(self.template), '--output-dir', str(self.output), *extra]

    def test_each_launch_gets_new_path_even_at_same_time_and_consumed_template(self):
        marker = self.template.with_name(self.template.name + '.consumed.json')
        marker.write_text('{"phase":"finished"}\n')
        before = marker.read_bytes()
        with patch('teleop_toolkit.trial_launcher.datetime') as clock:
            clock.now.return_value.strftime.return_value = '20260101T000000000000'
            first, second = self.prepare(), self.prepare()
        self.assertNotEqual(first, second)
        self.assertEqual(marker.read_bytes(), before)
        self.assertEqual(self.normal.read_bytes(), self.normal_before)
        self.assertFalse(Path(str(first) + '.consumed.json').exists())
        self.assertFalse(Path(str(second) + '.consumed.json').exists())

    def test_preserves_limits_confirmation_and_all_features(self):
        before = load_config(self.template)
        profile = self.prepare()
        raw = yaml.safe_load(profile.read_text())
        self.assertNotIn('_config_path', raw)
        self.assertEqual(raw['control'], before['control'])
        self.assertEqual(raw['safety'], before['safety'])
        self.assertEqual(raw['robot'], before['robot'])
        self.assertEqual(raw['recording'], before['recording'])
        self.assertEqual(raw['recording']['root'], str(self.root / 'datasets'))
        validate_config(load_config(profile), motion=True)

    def test_relative_restore_is_resolved_against_template_not_output(self):
        c = yaml.safe_load(self.template.read_text())
        c['control']['one_shot_restore_config'] = 'normal.yaml'
        self.template.write_text(yaml.safe_dump(c))
        generated = load_config(self.prepare())
        self.assertEqual(generated['control']['one_shot_restore_config'], str(self.normal))

    def test_false_confirmation_is_not_promoted_to_true(self):
        for section, key in (('fine', 'axes_confirmed'), ('safety', 'emergency_stop_confirmed')):
            with self.subTest(section=section):
                c = yaml.safe_load(self.template.read_text())
                target = c['control']['fine'] if section == 'fine' else c['safety']
                original = target[key]
                target[key] = False
                self.template.write_text(yaml.safe_dump(c))
                with self.assertRaises(ValueError):
                    self.prepare()
                self.assertFalse(self.output.exists())
                target[key] = original
                self.template.write_text(yaml.safe_dump(c))

    def test_missing_required_full_function_flag_is_rejected(self):
        original = self.template.read_text()
        for section, key in (('control', 'gripper_enabled'), ('control', 'arm_enabled'),
                             ('fine', 'enabled'), ('episodes', 'enabled'),
                             ('control', 'one_shot_free_workspace'), ('control', 'trial_mode')):
            with self.subTest(section=section, key=key):
                c = yaml.safe_load(original)
                target = (c['control']['fine'] if section == 'fine' else
                          c['recording']['episodes'] if section == 'episodes' else c[section])
                target[key] = False
                self.template.write_text(yaml.safe_dump(c))
                with self.assertRaises(ValueError):
                    self.prepare()
        self.template.write_text(original)

    def test_filename_collision_never_overwrites_existing_profile(self):
        with patch('teleop_toolkit.trial_launcher.datetime') as clock, \
             patch('teleop_toolkit.trial_launcher.uuid.uuid4') as identifier:
            clock.now.return_value.strftime.return_value = 'same-time'
            identifier.return_value.hex = 'sameuuid'
            first = self.prepare()
            before = first.read_bytes()
            with self.assertRaises(FileExistsError):
                self.prepare()
            self.assertEqual(first.read_bytes(), before)

    def test_prepare_only_never_calls_motion_cli(self):
        with patch('teleop_toolkit.cli.main') as cli, patch('sys.stdout', new_callable=io.StringIO):
            self.assertEqual(trial_launcher.main(self.argv('--prepare-only')), 0)
        cli.assert_not_called()
        self.assertEqual(len(list(self.output.glob('config.full-function-run-*.yaml'))), 1)

    def test_default_prepare_only_keeps_runs_separate_from_template(self):
        with patch.object(trial_launcher, 'DEFAULT_OUTPUT_DIR', self.output), \
             patch('teleop_toolkit.cli.main') as cli, \
             patch('sys.stdout', new_callable=io.StringIO):
            self.assertEqual(trial_launcher.main(
                ['--template', str(self.template), '--prepare-only']), 0)
        cli.assert_not_called()
        profile, = self.output.glob('config.full-function-run-*.yaml')
        self.assertEqual(list(self.template.parent.glob('config.full-function-run-*.yaml')), [])
        generated = load_config(profile)
        self.assertEqual(generated['control']['one_shot_restore_config'], str(self.normal))
        self.assertEqual(generated['recording']['root'], str(self.root / 'datasets'))
        self.assertFalse(Path(str(profile) + '.consumed.json').exists())

    def test_unlimited_full_function_preparation_preserves_rates_and_explains_duration(self):
        config = yaml.safe_load(self.template.read_text())
        config['control'].update(full_function_trial=True,
                                 unlimited_motion_budget=True, motion_budget_s=None)
        config['control']['fine'].update(linear_speed_m_s=.01, j6_speed_deg_s=6.)
        config['safety'].update(max_linear_speed_m_s=.03, max_angular_speed_deg_s=9.,
            max_joint_velocity_deg_s=12., max_joint_step_deg=.24,
            joint_limit_margin_deg=10., stop_confirmation_timeout_s=2.)
        self.template.write_text(yaml.safe_dump(config))
        with patch('teleop_toolkit.cli.main') as cli, \
             patch('builtins.input') as confirmation, \
             patch('sys.stdout', new_callable=io.StringIO) as output:
            self.assertEqual(trial_launcher.main(self.argv('--prepare-only')), 0)
        cli.assert_not_called()
        confirmation.assert_not_called()
        self.assertIn('运动总时长不限', output.getvalue())
        self.assertIn('30mm/s、9°/s', output.getvalue())
        self.assertIn('10mm/s、J6 6°/s', output.getvalue())
        self.assertNotIn('None秒', output.getvalue())
        profile, = self.output.glob('config.full-function-run-*.yaml')
        generated = load_config(profile)
        self.assertIsNone(generated['control']['motion_budget_s'])
        self.assertEqual(generated['control'], config['control'])
        self.assertEqual(generated['safety'], config['safety'])
        self.assertFalse(Path(str(profile) + '.consumed.json').exists())

    def test_main_passes_fresh_profile_to_original_enable_motion_cli(self):
        with patch('teleop_toolkit.cli.main', return_value=None) as cli, \
             patch('sys.stdout', new_callable=io.StringIO):
            self.assertEqual(trial_launcher.main(self.argv()), 0)
        args = cli.call_args.args[0]
        self.assertEqual(args[0], '--config')
        self.assertEqual(args[2:], ['run', '--enable-motion'])
        self.assertNotEqual(Path(args[1]), self.template)
        self.assertTrue(Path(args[1]).is_file())

    def test_task_menu_is_forwarded_to_live_entry_without_asking_before_ok(self):
        with patch('teleop_toolkit.cli.main') as live, patch('builtins.input') as request, \
             patch('sys.stdout', new_callable=io.StringIO) as console:
            self.assertEqual(trial_launcher.main(self.argv('--task-menu')), 0)
        request.assert_not_called()
        self.assertEqual(live.call_args.args[0][2:], ['run', '--enable-motion', '--task-menu'])
        self.assertIn('输入OK后选择采集任务', console.getvalue())
        self.assertNotIn('请选择你要执行的任务：', console.getvalue())

    def test_menu_prepare_only_does_not_prompt_or_call_live_entry(self):
        with patch('teleop_toolkit.cli.main') as live, patch('builtins.input') as request, \
             patch('sys.stdout', new_callable=io.StringIO):
            self.assertEqual(trial_launcher.main(self.argv('--task-menu', '--prepare-only')), 0)
        live.assert_not_called()
        request.assert_not_called()
        self.assertFalse(list(self.output.glob('*.consumed.json')))

    def test_task_override_changes_only_recording_label_and_not_template_or_motion(self):
        original = self.template.read_bytes()
        before = load_config(self.template)
        profile = trial_launcher.prepare_full_function_profile(
            self.template, self.output, task_name='抓取杯子')
        generated = load_config(profile)
        self.assertEqual(generated['recording']['task_name'], '抓取杯子')
        self.assertEqual(generated['recording']['root'], before['recording']['root'])
        for section in ('robot', 'control', 'safety', 'alignment'):
            self.assertEqual(generated[section], before[section])
        self.assertEqual(self.template.read_bytes(), original)
        self.assertFalse((self.root / 'datasets').exists())

    def test_prepare_only_prints_task_path_and_new_trigger_mapping_without_device_calls(self):
        with patch('teleop_toolkit.cli.main') as live, patch('builtins.input') as confirm, \
             patch('sys.stdout', new_callable=io.StringIO) as console:
            result = trial_launcher.main(self.argv('--task', 'pick_cup', '--prepare-only'))
        self.assertEqual(result, 0)
        live.assert_not_called()
        confirm.assert_not_called()
        self.assertIn(str(self.root / 'datasets/pick_cup'), console.getvalue())
        self.assertIn('左Trigger按一下开始、再按一下结束保存', console.getvalue())
        self.assertNotIn('长按', console.getvalue())
        self.assertFalse((self.root / 'datasets').exists())

    def test_invalid_task_never_generates_a_profile_or_calls_the_motion_cli(self):
        with patch('teleop_toolkit.cli.main') as live, \
             patch('sys.stderr', new_callable=io.StringIO):
            self.assertEqual(trial_launcher.main(self.argv('--task', '../other', '--prepare-only')), 1)
        live.assert_not_called()
        self.assertEqual(list(self.output.glob('config.full-function-run-*.yaml')), [])

    def test_lock_contention_does_not_generate_profile_or_call_cli(self):
        self.output.mkdir()
        with (self.output / '.full-function-launch.lock').open('a') as lock:
            fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
            with patch('teleop_toolkit.cli.main') as cli, patch('sys.stderr', new_callable=io.StringIO):
                self.assertEqual(trial_launcher.main(self.argv()), 1)
            cli.assert_not_called()
            self.assertEqual(list(self.output.glob('config.full-function-run-*.yaml')), [])

    def test_lock_is_held_for_cli_and_released_on_return(self):
        def inside_cli(_):
            with (self.output / '.full-function-launch.lock').open('a') as lock:
                with self.assertRaises(BlockingIOError):
                    fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        with patch('teleop_toolkit.cli.main', side_effect=inside_cli), \
             patch('sys.stdout', new_callable=io.StringIO):
            self.assertEqual(trial_launcher.main(self.argv()), 0)
        with (self.output / '.full-function-launch.lock').open('a') as lock:
            fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)

    def test_cli_cancel_releases_lock_and_does_not_consume_configuration(self):
        with patch('teleop_toolkit.cli.main', side_effect=SystemExit(130)), \
             patch('sys.stdout', new_callable=io.StringIO):
            with self.assertRaises(SystemExit) as caught:
                trial_launcher.main(self.argv())
        self.assertEqual(caught.exception.code, 130)
        self.assertFalse(list(self.output.glob('*.consumed.json')))
        with (self.output / '.full-function-launch.lock').open('a') as lock:
            fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)


if __name__ == '__main__':
    unittest.main()
