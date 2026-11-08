"""SDK stop-button reads never require pose or initialize real devices."""
import unittest

from teleop_toolkit.hardware import XrSource


class SDK:
    def __init__(self, **overrides):
        self.values=dict(get_time_stamp_ns=123,get_right_grip=1.,get_right_trigger=1.,
            get_left_axis_click=True,get_right_axis_click=False,get_A_button=False,
            get_B_button=False,get_Y_button=False,get_left_axis=[0.,0.],get_right_axis=[0.,0.])
        self.values.update(overrides)
    def __getattr__(self,key):
        if key not in self.values:raise AttributeError(key)
        return lambda:self.values[key]


class OperatorInputTests(unittest.TestCase):
    def read(self,sdk):
        source=XrSource(sdk=sdk);source.connected=True
        return source.read_operator_controls()

    def test_stop_read_succeeds_with_no_pose_api(self):
        result=self.read(SDK())
        self.assertTrue(result['valid'])
        self.assertTrue(result['left_click'])
        self.assertEqual(result['trigger'],1.)

    def test_absent_click_api_is_explicitly_unavailable(self):
        sdk=SDK();del sdk.values['get_left_axis_click']
        result=self.read(sdk)
        self.assertFalse(result['valid'])
        self.assertIn('get_left_axis_click',result['error'])

    def test_invalid_values_are_never_interpreted_as_button_releases(self):
        for key,value in (('get_left_axis_click','false'),('get_right_trigger',float('nan')),
                          ('get_right_grip',True),('get_right_axis',[0.,2.]),
                          ('get_time_stamp_ns',True),('get_time_stamp_ns',0)):
            with self.subTest(key=key,value=value):self.assertFalse(self.read(SDK(**{key:value}))['valid'])

    def test_incoherent_cache_read_retries_then_fails_closed(self):
        sdk=SDK();count=[0]
        def timestamp():count[0]+=1;return count[0]
        sdk.get_time_stamp_ns=timestamp
        result=self.read(sdk)
        self.assertFalse(result['valid'])
        self.assertEqual(count[0],6)

    def test_disconnected_read_never_initializes_sdk(self):
        with self.assertRaises(RuntimeError):XrSource(sdk=SDK()).read_operator_controls()


if __name__=='__main__':unittest.main()
