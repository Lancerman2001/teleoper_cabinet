"""Stop/exit remains available in integrated gripper preparation, with mocks."""
import unittest
from unittest.mock import Mock,patch

import test_operator_stop_runtime as stop_runtime


class OperatorStartupTests(unittest.TestCase):
    def exercise(self,**options):
        worker=Mock();worker.command_timeout_s=1.
        worker.start.return_value=dict(state=dict(enable_state=1,status=1,error=0,mode=1,
            current_force=0,temperature=20,actpos=1000),tool_voltage_type=2,bootstrap_phase='READY')
        worker.poll.return_value=[];worker.close.return_value=[]
        def setup(c,robot):c['control'].update(gripper_enabled=True,gripper_startup_in_teleop=True)
        with patch('teleop_toolkit.runtime.GripperWorker',return_value=worker):
            result=stop_runtime.OperatorStopRuntimeTests().exercise(setup=setup,**options)
        return result,worker

    def test_left_click_at_startup_stops_and_exits_before_any_jaw_or_arm_move(self):
        r,w=self.exercise(initial_exit=True)
        self.assertIsNone(r.error,r.console)
        self.assertEqual(r.metadata['result'],'operator_stop_exit')
        self.assertEqual(r.robot.sent_times,[])
        self.assertEqual(r.metadata['gripper_startup']['result'],'operator_stop_exit')
        w.submit.assert_not_called();w.submit_bootstrap.assert_not_called()
        w.close.assert_called_once()

    def test_already_ready_gripper_enters_control_without_an_automatic_move(self):
        r,w=self.exercise(kind='exit')
        self.assertIsNone(r.error,r.console)
        self.assertEqual(r.metadata['result'],'operator_stop_exit')
        self.assertTrue(r.robot.sent_times)
        self.assertEqual(r.metadata['gripper_startup']['result'],'ready')
        w.submit.assert_not_called();w.submit_bootstrap.assert_not_called()


if __name__=='__main__':unittest.main()
