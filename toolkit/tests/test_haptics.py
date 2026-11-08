"""Notification protocol and process isolation, always using fake XR SDKs."""
import json
import time
import unittest

from teleop_toolkit.haptics import HapticNotifier,J4LimitWarning,haptic_message


class FakeSdk:
    def init(self):pass
    def close(self):pass
    def device_control_json(self,device,payload):
        assert device=='synthetic-headset'
        frame=json.loads(payload);assert frame['functionName']=='TeleopHapticV1'
        pulse=json.loads(frame['value']);assert 0<=pulse['amplitude']<=.5


class HangingSdk(FakeSdk):
    def device_control_json(self,*args):time.sleep(60.)


class HapticTests(unittest.TestCase):
    def test_message_is_bounded_and_explicitly_right_hand(self):
        value=json.loads(haptic_message());pulse=json.loads(value['value'])
        self.assertEqual(pulse['protocol'],1);self.assertEqual(pulse['hand'],1)
        for a,d in ((1.,100),(.3,1000),(True,100),(.2,True),(float('nan'),100)):
            with self.assertRaises(ValueError):haptic_message(a,d)

    def test_unconfirmed_receiver_does_not_start_any_sdk_process(self):
        for config in ({},{'enabled':True,'device_id':'synthetic-headset'},
                       {'enabled':True,'receiver_confirmed':True}):
            n=HapticNotifier(config,sdk_factory=FakeSdk)
            self.assertFalse(n.start());self.assertIsNone(n.process);n.close()

    def test_fake_sdk_worker_ack_is_not_claimed_as_physical_vibration(self):
        n=HapticNotifier(dict(enabled=True,receiver_confirmed=True,device_id='synthetic-headset'),sdk_factory=FakeSdk)
        try:
            self.assertTrue(n.start());self.assertTrue(n.notify(now_ns=1000000000))
            self.assertFalse(n.notify(now_ns=1100000000))
            events=[];end=time.monotonic()+3.
            while not events and time.monotonic()<end:events=n.events();time.sleep(.01)
            self.assertTrue(events)
            self.assertFalse(events[0]['physical_vibration_confirmed'])
        finally:n.close()

    def test_hung_haptic_sdk_cannot_hang_shutdown(self):
        n=HapticNotifier(dict(enabled=True,receiver_confirmed=True,device_id='synthetic-headset'),sdk_factory=HangingSdk)
        n.start();n.notify();time.sleep(.3)
        started=time.monotonic();n.close()
        self.assertLess(time.monotonic()-started,1.5)
        self.assertFalse(n.process.is_alive())

    def test_limit_warning_threshold_and_rate_limit(self):
        w=J4LimitWarning(-168.,168.)
        self.assertIsNone(w.update(140.,1))
        event=w.update(157.,2);self.assertEqual(event['remaining_deg'],11.)
        self.assertIsNone(w.update(158.,3))
        self.assertIsNotNone(w.update(-167.,1000000002))
        w.update(100.,1000000003);self.assertFalse(w.near)


if __name__=='__main__':unittest.main()
