"""Exercise real fine-mode runtime/stop/recording plumbing with fake devices."""
from copy import deepcopy
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from teleop_toolkit import hardware
from teleop_toolkit.config import load_config
from teleop_toolkit.runtime import run_live
from teleop_toolkit.simulation import SimulatedRobot


class VirtualClock:
    def __init__(self):
        self.now = 100.

    def monotonic(self):
        return self.now

    def monotonic_ns(self):
        return round(self.now*1e9)

    def sleep(self, seconds):
        self.now += max(0., seconds)


class FineLoopRobot(SimulatedRobot):
    # Use the real local proof validator while all device IO is synthetic.
    resume_arm_motion = hardware.RealManBackend.resume_arm_motion

    def __init__(self, clock, config, motion=True):
        super().__init__(motion_enabled=motion)
        self.clock, self.config = clock, dict(config)
        self.connected = False
        self._arm_stop_latched = False
        self.last_stop_report = None
        self.stop_confirmation_timeout_s = 1.
        self.sent_times = []
        self.resume_times = []

    def connect(self):
        self.connected = True
        return super().connect()

    def _require_motion(self):
        if not self.connected or not self.motion_enabled:
            raise PermissionError("Synthetic actuator is not enabled")

    def read(self, now_ns=None):
        return super().read(self.clock.monotonic_ns())

    def send_joint(self, joints):
        if self._arm_stop_latched:
            raise AssertionError("A joint target passed the stop latch")
        self.sent_times.append(self.clock.monotonic_ns())
        super().send_joint(joints)

    def stop(self):
        self._require_motion()
        self._arm_stop_latched = True
        super().stop()
        now = self.clock.monotonic_ns()
        self.last_stop_report = dict(type="stop_without_target", stop_mode="quick",
            stop_started_ns=now, stop_sdk_returned_ns=now, stop_sdk_return_code=0,
            hold_attempted=False, hold_succeeded=False, error=None)
        return self.last_stop_report

    def stop_all(self):
        return self.stop()

    def close(self):
        self.connected = False
        super().close()


class FineLoopSource:
    def __init__(self, clock, *, always_active=False, invalid_at=None):
        self.clock, self.always_active, self.invalid_at = clock, always_active, invalid_at
        self.i = self.motion_reads = 0
        self.read_times = []
        self.closed = False

    def connect(self):
        pass

    def read(self):
        self.i += 1
        self.read_times.append(self.clock.monotonic_ns())
        # Pose jumps after entering fine mode must not drive or invalidate it.
        hand = [.2, .5, -.3] if self.i <= 3 else [20.*(-1)**self.i, 10., -30.]
        return SimpleNamespace(timestamp_ns=self.i*20_000_000,
            right_pose=np.r_[hand, 0., 0., 0., 1.],
            right_grip=float(self.i >= 4), right_trigger=0., right_a=False, right_b=False)

    def read_motion_controls(self):
        self.motion_reads += 1
        right, left = (0., 0.), (0., 0.)
        if self.i >= 5 and (self.always_active or 5 <= self.i < 12):
            right, left = (.2, .9), (-.8, .3)
        elif 35 <= self.i < 70:
            right, left = (.9, .3), (.2, .8)
        return dict(valid=self.i != self.invalid_at,
            timestamp_ns=self.i*20_000_000, pc_read_ns=self.clock.monotonic_ns(),
            right_axis=right, left_axis=left, left_y=self.i == 3)

    def read_left_controls(self):
        raise AssertionError("Disabled episode recorder must not read recording controls")

    def close(self):
        self.closed = True


class FineRuntimeTests(unittest.TestCase):
    def exercise(self, *, motion=True, budget=10., always_active=False, invalid_at=None):
        config = deepcopy(load_config())
        config["robot"]["stop_mode"] = "quick"
        config["control"].update(backend="joint", arm_enabled=True,
            gripper_enabled=False, motion_budget_s=budget)
        config["control"]["fine"] = dict(enabled=True, axes_confirmed=True,
            deadzone=.15, response_exponent=2., linear_speed_m_s=.005,
            j6_speed_deg_s=3., max_position_lead_m=.002, max_orientation_lead_deg=2.)
        config["safety"].update(axes_confirmed=True, emergency_stop_confirmed=True,
            workspace={axis: {"min": -1., "max": 1.} for axis in "xyz"})
        config["recording"]["camera"]["enabled"] = False
        config["recording"]["episodes"] = {"enabled": False}
        clock = VirtualClock()
        robot = FineLoopRobot(clock, config["robot"], motion=motion)
        # The real backend receives this same setting from run_live. Keep the
        # fake proof validator consistent with the monitor's configured deadline.
        robot.stop_confirmation_timeout_s = float(
            config['safety'].get('stop_confirmation_timeout_s', 1.))
        source = FineLoopSource(clock, always_active=always_active, invalid_at=invalid_at)
        result = error = None
        with tempfile.TemporaryDirectory() as directory:
            config["recording"]["root"] = directory
            with patch.object(hardware, "RealManBackend", return_value=robot), \
                 patch.object(hardware, "XrSource", return_value=source), \
                 patch("builtins.input", return_value="OK"), \
                 patch("sys.stdout", new_callable=io.StringIO) as output, \
                 patch("teleop_toolkit.runtime.time.monotonic", side_effect=clock.monotonic), \
                 patch("teleop_toolkit.runtime.time.monotonic_ns", side_effect=clock.monotonic_ns), \
                 patch("teleop_toolkit.runtime.time.sleep", side_effect=clock.sleep):
                try:
                    result = run_live(config, enable_motion=motion, seconds=2.)
                except Exception as exc:
                    error = f"{type(exc).__name__}: {exc}"
            path = next(Path(directory).glob("session-*"), None)
            metadata = {} if path is None else json.loads((path/"session.json").read_text())
            rows = [] if path is None else [json.loads(x) for x in (path/"states.jsonl").read_text().splitlines()]
            events = [] if path is None else [json.loads(x) for x in (path/"events.jsonl").read_text().splitlines()]
        return SimpleNamespace(result=result, error=error, metadata=metadata,
            rows=rows, events=events, robot=robot, source=source, console=output.getvalue())

    def test_fine_neutral_stop_rearms_with_grip_held_and_records_both_sticks(self):
        trial = self.exercise()
        self.assertIsNone(trial.error, trial.console)
        self.assertEqual(trial.result["result"], "duration_limit")
        self.assertTrue(trial.robot.closed and trial.source.closed)
        self.assertEqual(trial.source.motion_reads, trial.source.i)
        self.assertGreaterEqual(trial.source.i, 99)
        self.assertGreater(trial.result["arm_tx"], 20)
        self.assertEqual(trial.result["gripper_tx"], 0)
        self.assertFalse(trial.metadata["motion_budget_exhausted"])
        self.assertIsNotNone(trial.metadata["motion_budget_deadline_ns"])
        switches = [x for x in trial.events if x.get("event") == "control_mode_changed"]
        self.assertEqual([x["control_mode"] for x in switches], ["fine"])
        active = [x for x in trial.rows if x["demonstration_valid"]]
        self.assertTrue(all(x["control_mode"] == "fine" for x in active))
        first = [x for x in active if x["motion_controls"]["timestamp_ns"] < 12*20_000_000]
        resumed = [x for x in active if 35*20_000_000 <= x["motion_controls"]["timestamp_ns"] < 70*20_000_000]
        self.assertGreater(len(first), 0)
        self.assertGreater(len(resumed), 0)
        self.assertGreater(resumed[-1]["arm_tx"], first[-1]["arm_tx"])
        self.assertEqual([x["axis"] for x in first[0]["fine_axes"]], ["right_y", "left_x"])
        self.assertEqual(first[0]["motion_controls"]["right_axis"], [.2, .9])
        self.assertEqual(first[0]["motion_controls"]["left_axis"], [-.8, .3])
        self.assertEqual([x["axis"] for x in resumed[0]["fine_axes"]], ["right_x", "left_y"])
        rearm = [x for x in trial.events if x.get("event") == "arm_rearm_authorized"]
        self.assertGreaterEqual(len(rearm), 1)
        self.assertTrue(all(x["rearm_source"] == "fine_neutral" and x["actual_grip"] == 1. for x in rearm))
        requests = [x for x in trial.events if x.get("event") == "stop_requested"]
        confirmations = [x for x in trial.events if x.get("event") == "stop_confirmed"]
        self.assertGreaterEqual(len(requests), 2)
        self.assertEqual(len(requests), len(confirmations))
        self.assertFalse(any(x.get("event") in ("fault", "stop_unconfirmed") for x in trial.events))
        for requested in requests:
            confirmed = next(x for x in confirmations
                if x["requested_monotonic_ns"] == requested["requested_monotonic_ns"])
            self.assertFalse(any(requested["pc_monotonic_ns"] <= t <= confirmed["pc_monotonic_ns"]
                for t in trial.robot.sent_times))

    def test_fine_motion_starts_and_exhausts_the_same_runtime_budget(self):
        trial = self.exercise(budget=.25, always_active=True)
        self.assertIsNone(trial.error, trial.console)
        self.assertTrue(trial.metadata["motion_budget_exhausted"])
        started = [x for x in trial.events if x.get("event") == "motion_budget_started"]
        exhausted = [x for x in trial.events if x.get("event") == "motion_budget_exhausted"]
        self.assertEqual(len(started), 1)
        self.assertEqual(len(exhausted), 1)
        deadline = trial.metadata["motion_budget_deadline_ns"]
        self.assertTrue(all(t < deadline for t in trial.robot.sent_times))
        final = trial.rows[-1]
        self.assertEqual(final["status"], "motion_budget_exhausted")
        self.assertGreater(final["arm_tx"], 0)

    def test_invalid_axis_sample_stops_without_held_stick_auto_restart(self):
        trial = self.exercise(always_active=True, invalid_at=8)
        self.assertIsNone(trial.error, trial.console)
        self.assertGreater(trial.result["arm_tx"], 0)
        invalid = [x for x in trial.rows if x["status"] == "fine_input_unavailable"]
        self.assertEqual(len(invalid), 1)
        self.assertTrue(all(t < invalid[0]["pc_monotonic_ns"] for t in trial.robot.sent_times))
        self.assertFalse(any(x.get("event") == "arm_rearm_authorized" for x in trial.events))
        self.assertEqual(trial.result["stop_unconfirmed"] if "stop_unconfirmed" in trial.result else 0, 0)


if __name__ == "__main__":
    unittest.main()
