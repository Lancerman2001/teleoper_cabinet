"""Stop buttons with synthetic inputs only; no device SDK is initialized."""
from copy import deepcopy
import unittest
from unittest.mock import Mock

from teleop_toolkit.config import load_config, validate_config
from teleop_toolkit.operator_stop import OperatorButtons
from teleop_toolkit.control import Decision
from teleop_toolkit.runtime import dispatch


def sample(now, **changes):
    value = dict(valid=True, timestamp_ns=now, pc_read_ns=now, grip=0., trigger=0.,
        left_click=False, right_click=False, a=False, b=False, y=False,
        right_axis=[0., 0.], left_axis=[0., 0.])
    value.update(changes)
    return value


class OperatorStopTests(unittest.TestCase):
    def make(self):
        return OperatorButtons(load_config())

    def test_left_click_stops_and_exits_on_first_sample(self):
        gate = self.make(); gate.observe(sample(1, left_click=True), 1)
        self.assertTrue(gate.latched and gate.exit_requested and gate.take_stop_request())
        self.assertFalse(gate.take_stop_request())

    def test_trigger_with_grip_stops_without_release_or_edge(self):
        gate = self.make(); gate.observe(sample(1, grip=1., trigger=1.), 1)
        self.assertTrue(gate.latched and gate.take_stop_request())
        for i in range(2, 5):
            gate.observe(sample(i, grip=1., trigger=1.), i, stopped=True)
            self.assertTrue(gate.latched)
            self.assertFalse(gate.reset_requested or gate.take_stop_request())

    def test_idle_trigger_preserves_alignment(self):
        gate = self.make(); gate.observe(sample(1), 1)
        gate.observe(sample(2, trigger=1.), 2)
        self.assertFalse(gate.latched)

    def test_trigger_stops_motion_or_pending_stop_even_with_grip_released(self):
        for mode in ('moving', 'stopping'):
            gate = self.make();gate.observe(sample(1), 1)
            gate.observe(sample(2, trigger=1.), 2, **{mode:True})
            self.assertTrue(gate.latched)

    def test_release_never_clears_latch_without_a_new_trigger(self):
        gate = self.make();gate.observe(sample(1, grip=1., trigger=1.), 1)
        gate.take_stop_request()
        for i in range(2, 6):
            gate.observe(sample(i), i, stopped=True)
            self.assertTrue(gate.latched)
            self.assertFalse(gate.reset_requested)
        gate.observe(sample(6, trigger=1.), 6, stopped=True)
        self.assertTrue(gate.reset_requested)
        gate.complete_reset(6)
        self.assertFalse(gate.blocked)

    def test_release_before_confirmation_does_not_authorize_reset(self):
        gate = self.make();gate.observe(sample(1, grip=1., trigger=1.), 1)
        gate.observe(sample(2), 2)
        gate.observe(sample(3, trigger=1.), 3, stopped=True)
        self.assertFalse(gate.reset_requested)

    def test_buttons_grip_or_non_neutral_sticks_block_reset(self):
        for change in (dict(grip=1.),dict(a=True),dict(b=True),dict(y=True),
                       dict(right_click=True),dict(left_axis=[.5,0.]),dict(right_axis=[0.,.5])):
            gate=self.make();gate.observe(sample(1,grip=1.,trigger=1.),1)
            gate.observe(sample(2),2,stopped=True)
            gate.observe(sample(3,**change),3,stopped=True)
            gate.observe(sample(4,trigger=1.),4,stopped=True)
            self.assertFalse(gate.reset_requested,change)

    def test_reconnect_or_invalid_input_preserves_lock(self):
        gate=self.make();gate.observe(sample(100),100)
        gate.observe(sample(101,grip=1.,trigger=1.),101)
        gate.observe(dict(valid=False),102,stopped=True)
        gate.observe(sample(1),103,stopped=True)
        self.assertTrue(gate.latched)
        gate.observe(sample(2,pc_read_ns=104,trigger=1.),104,stopped=True)
        self.assertFalse(gate.reset_requested)

    def test_unavailable_operator_input_fails_closed_after_arming(self):
        gate=self.make();gate.observe(sample(1),1)
        gate.observe(dict(valid=False),2)
        self.assertTrue(gate.latched and gate.take_stop_request())

    def test_malformed_and_stale_inputs_do_not_authorize_reset(self):
        for change in (dict(trigger=float('nan')),dict(left_click='false'),
                       dict(left_axis=[True,0.]),dict(timestamp_ns=True),dict(pc_read_ns=999)):
            gate=self.make();gate.observe(sample(1,grip=1.,trigger=1.),1)
            gate.observe(sample(2),2,stopped=True)
            gate.observe(sample(3,**change),3,stopped=True)
            self.assertTrue(gate.blocked)
            self.assertFalse(gate.reset_requested)

    def test_stalled_stream_cannot_reset(self):
        gate=self.make();gate.observe(sample(1),1)
        gate.observe(sample(1,pc_read_ns=300000001),300000001)
        self.assertTrue(gate.latched)

    def test_left_exit_escalates_a_trigger_stop_and_cannot_be_reset(self):
        gate=self.make();gate.observe(sample(1,grip=1.,trigger=1.),1)
        gate.observe(sample(2,left_click=True),2,stopped=True)
        gate.observe(sample(3),3,stopped=True)
        gate.observe(sample(4,trigger=1.),4,stopped=True)
        self.assertTrue(gate.exit_requested and gate.blocked)
        with self.assertRaises(RuntimeError):gate.complete_reset(4)

    def test_feature_flag_is_strictly_boolean(self):
        for value in (0,1,None,'true',[],{}):
            c=deepcopy(load_config());c['control']['operator_stop_buttons']=value
            with self.subTest(value=value),self.assertRaisesRegex(ValueError,'operator_stop_buttons'):
                validate_config(c)

    def test_operator_stop_precedes_gripper_cancellation_and_discards_same_tick_jaw_request(self):
        order=[];robot=Mock();worker=Mock()
        robot.stop.side_effect=lambda:order.append('arm_stop')
        worker.cancel_pending.side_effect=lambda **_:order.append('cancel_jaw')
        robot.stop.return_value=None
        decision=Decision('HOLD','operator_trigger_stop',request_stop=True,gripper_position=1000)
        dispatch(decision,robot,'joint',True,{},gripper_worker=worker)
        self.assertEqual(order,['arm_stop','cancel_jaw'])
        worker.submit.assert_not_called();robot.send_joint.assert_not_called()


if __name__ == '__main__':
    unittest.main()
