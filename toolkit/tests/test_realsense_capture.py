"""RealSense capture contract, using a fake SDK and clocks; no camera is opened."""
from __future__ import annotations

import json
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from teleop_toolkit.realsense_capture import RealSenseCapture


class FakeSensor:
    def __init__(self, supported=True, option_error=False):
        self.supported = supported
        self.option_error = option_error
        self.enabled = False
        self.settings = []

    def supports(self, key):
        return True if key == "name" else self.supported

    def get_info(self, key):
        return "Fake sensor"

    def set_option(self, key, value):
        if self.option_error:
            raise RuntimeError("optional global clock unavailable")
        self.enabled = bool(value)
        self.settings.append((key, value))

    def get_option(self, key):
        return float(self.enabled)


class FakeDevice:
    def __init__(self, serial="one", name="Intel RealSense D435", sensors=None):
        self.info = {"name": name, "serial_number": serial,
                     "firmware_version": "fake-fw", "usb_type_descriptor": "3.2"}
        self.sensors = sensors if sensors is not None else [FakeSensor(), FakeSensor()]
        self.scale_calls = 0

    def supports(self, key):
        return key in self.info

    def get_info(self, key):
        return self.info[key]

    def query_sensors(self):
        return self.sensors

    def first_depth_sensor(self):
        self.scale_calls += 1
        return SimpleNamespace(get_depth_scale=lambda: .001)


class FakeProfile:
    def __init__(self, kind, fmt, sdk):
        self.kind, self.fmt, self.sdk = kind, fmt, sdk

    def as_video_stream_profile(self):
        return self

    def width(self):
        return 2

    def height(self):
        return 1

    def fps(self):
        return 30

    def format(self):
        return self.fmt

    def get_intrinsics(self):
        return SimpleNamespace(width=2, height=1, fx=10., fy=11., ppx=.5, ppy=.4,
                               model="distortion.none", coeffs=[0.] * 5)

    def get_extrinsics_to(self, other):
        self.sdk.extrinsic_calls.append((self.kind, other.kind))
        return SimpleNamespace(rotation=[1., 0., 0., 0., 1., 0., 0., 0., 1.],
                               translation=[.01, .02, .03])


class FakeConfig:
    def __init__(self):
        self.serial = None
        self.streams = []

    def enable_device(self, serial):
        self.serial = serial

    def enable_stream(self, *args):
        self.streams.append(args)


class FakePipeline:
    def __init__(self, sdk):
        self.sdk = sdk
        self.start_calls = self.stop_calls = 0
        self.queue = []

    def start(self, config):
        self.start_calls += 1
        self.config = config
        if self.sdk.start_error:
            raise RuntimeError("fake pipeline start failed")
        device = next(device for device in self.sdk.devices if device.info["serial_number"] == config.serial)
        profiles = {kind: FakeProfile(kind, self.sdk.forced_format or fmt, self.sdk)
                    for kind, width, height, fmt, fps in config.streams}
        return SimpleNamespace(get_device=lambda: device, get_stream=lambda kind: profiles[kind])

    def try_wait_for_frames(self, timeout_ms):
        self.last_timeout = timeout_ms
        if not self.queue:
            return False, None
        return True, self.queue.pop(0)

    def stop(self):
        self.stop_calls += 1


class FakeSDK:
    camera_info = SimpleNamespace(name="name", serial_number="serial_number",
                                  firmware_version="firmware_version", usb_type_descriptor="usb_type_descriptor")
    option = SimpleNamespace(global_time_enabled="global_time_enabled")
    stream = SimpleNamespace(color="color", depth="depth")
    format = SimpleNamespace(bgr8="bgr8", z16="z16")
    frame_metadata_value = SimpleNamespace(frame_timestamp="frame_timestamp", sensor_timestamp="sensor_timestamp",
        actual_exposure="actual_exposure", backend_timestamp="backend_timestamp", time_of_arrival="time_of_arrival",
        frame_counter="frame_counter", actual_fps="actual_fps", auto_exposure="auto_exposure")

    def __init__(self, devices=None):
        self.devices = devices if devices is not None else [FakeDevice()]
        self.pipelines = []
        self.extrinsic_calls = []
        self.start_error = False
        self.forced_format = None

    def context(self):
        return SimpleNamespace(query_devices=lambda: self.devices)

    def config(self):
        return FakeConfig()

    def pipeline(self, context):
        pipeline = FakePipeline(self)
        self.pipelines.append(pipeline)
        return pipeline


class FakeFrame:
    def __init__(self, kind="rgb", number=1, timestamp_ms=0., domain="global_time", raw=None):
        self.number, self.timestamp, self.domain = number, timestamp_ms, domain
        self.image = (np.array([[[10, 20, 30], [40, 50, 60]]], dtype=np.uint8) if kind == "rgb"
                      else np.array([[100, 200]], dtype=np.uint16))
        self.raw = raw or {}

    def get_frame_number(self):
        return self.number

    def get_timestamp(self):
        return self.timestamp

    def get_frame_timestamp_domain(self):
        return "timestamp_domain." + self.domain

    def get_data(self):
        return self.image

    def supports_frame_metadata(self, key):
        return key in self.raw

    def get_frame_metadata(self, key):
        return self.raw[key]


def frameset(rgb=None, depth=None):
    return SimpleNamespace(get_color_frame=lambda: rgb, get_depth_frame=lambda: depth)


class FakeClock:
    def __init__(self):
        self.mono = 10_000_000_000
        self.wall = 1_000_000_000_000

    def advance(self, ms=33, wall_jump_ms=0):
        self.mono += ms * 1_000_000
        self.wall += (ms + wall_jump_ms) * 1_000_000

    def frame(self, kind="rgb", number=1, age_ms=20, domain="global_time", **kwargs):
        return FakeFrame(kind, number, self.wall / 1e6 - age_ms, domain, **kwargs)


class CaptureTests(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()
        self.monotonic = patch("teleop_toolkit.realsense_capture.time.monotonic_ns", lambda: self.clock.mono)
        self.wall = patch("teleop_toolkit.realsense_capture.time.time_ns", lambda: self.clock.wall)
        self.monotonic.start()
        self.wall.start()
        self.addCleanup(self.monotonic.stop)
        self.addCleanup(self.wall.stop)

    def capture(self, mode="rgbd", sdk=None, config=None):
        sdk = sdk or FakeSDK()
        capture = RealSenseCapture(config or {}, mode, sdk)
        self.addCleanup(capture.close)
        metadata = capture.start()
        return capture, sdk, metadata

    def enqueue(self, sdk, rgb=None, depth=None):
        sdk.pipelines[-1].queue.append(frameset(rgb, depth))

    def test_lazy_import_and_invalid_configuration_do_not_open_devices(self):
        with patch("teleop_toolkit.realsense_capture.importlib.import_module") as loader:
            RealSenseCapture({})
            loader.assert_not_called()
            for config in ({"width": 0}, {"fps": True}, {"height": 1.5}, {"serial": 2},
                           {"clock_jump_threshold_ms": float("nan")}, {"global_time_enabled": 1}):
                with self.subTest(config=config), self.assertRaises(ValueError):
                    RealSenseCapture(config)
            with self.assertRaises(ValueError):
                RealSenseCapture({}, "both")
            loader.assert_not_called()

    def test_start_imports_sdk_only_when_needed(self):
        sdk = FakeSDK()
        capture = RealSenseCapture({})
        self.addCleanup(capture.close)
        with patch("teleop_toolkit.realsense_capture.importlib.import_module", return_value=sdk) as loader:
            capture.start()
        loader.assert_called_once_with("pyrealsense2")

    def test_modes_enable_only_selected_formats_and_preserve_bgr_z16(self):
        for mode, expected in (("rgb", ["color"]), ("depth", ["depth"]), ("rgbd", ["color", "depth"])):
            with self.subTest(mode=mode):
                capture, sdk, metadata = self.capture(mode)
                requested = sdk.pipelines[-1].config.streams
                self.assertEqual([row[0] for row in requested], expected)
                self.assertTrue(all(row[1:3] == (640, 480) and row[-1] == 30 for row in requested))
                self.assertEqual([row[3] for row in requested], ["bgr8" if k == "color" else "z16" for k in expected])
                self.enqueue(sdk, self.clock.frame(), self.clock.frame("depth"))
                result = capture.read()
                self.assertEqual([frame.stream for frame in result], ["rgb" if k == "color" else k for k in expected])
                for frame in result:
                    if frame.stream == "rgb":
                        np.testing.assert_array_equal(frame.image[0, 0], [10, 20, 30])
                    else:
                        self.assertEqual(frame.image.dtype, np.uint16)
                        self.assertEqual(int(frame.image[0, 0]), 100)
                self.assertEqual(sdk.devices[0].scale_calls, 0 if mode == "rgb" else 1)
                self.assertEqual(sdk.extrinsic_calls, [("depth", "color")] if mode == "rgbd" else [])
                json.dumps(metadata, allow_nan=False)

    def test_metadata_records_actual_profile_intrinsics_scale_and_extrinsics(self):
        _, _, metadata = self.capture()
        self.assertEqual(metadata["device"]["serial"], "one")
        self.assertEqual(metadata["device"]["firmware"], "fake-fw")
        self.assertEqual(metadata["streams"]["rgb"]["width"], 2)
        self.assertEqual(metadata["streams"]["depth"]["intrinsics"]["fx"], 10.)
        self.assertEqual(metadata["depth_scale_m"], .001)
        self.assertEqual(metadata["depth_to_rgb_extrinsics"]["translation_m"], [.01, .02, .03])
        self.assertFalse(metadata["hardware_synchronized"])
        self.assertFalse(metadata["alignment_enabled"])
        self.assertFalse(metadata["filters_enabled"])
        self.assertFalse(metadata["pointcloud_enabled"])

    def test_selection_rejects_no_supported_camera_and_ambiguous_cameras_before_pipeline(self):
        for devices in ([], [FakeDevice(name="Intel RealSense D455")],
                        [FakeDevice("one"), FakeDevice("two", "Intel RealSense D435i")],
                        [FakeDevice(name="Intel RealSense D435if")]):
            with self.subTest(devices=[d.info for d in devices]):
                sdk = FakeSDK(devices)
                with self.assertRaisesRegex(RuntimeError, "exactly one"):
                    RealSenseCapture({}, sdk=sdk).start()
                self.assertEqual(sdk.pipelines, [])

    def test_explicit_serial_selects_supported_camera_and_never_other_model(self):
        sdk = FakeSDK([FakeDevice("one"), FakeDevice("two", "Intel RealSense D435i"), FakeDevice("other", "D455")])
        _, _, metadata = self.capture(sdk=sdk, config={"serial": "two"})
        self.assertEqual(metadata["device"]["serial"], "two")
        self.assertEqual(sdk.pipelines[-1].config.serial, "two")
        with self.assertRaisesRegex(RuntimeError, "serial"):
            RealSenseCapture({"serial": "other"}, sdk=sdk).start()
        self.assertEqual(len(sdk.pipelines), 1)

    def test_linux_usb_camera_name_is_supported(self):
        _, _, metadata = self.capture(sdk=FakeSDK([FakeDevice(name="Intel(R) RealSense(TM) Depth Camera 435")]))
        self.assertEqual(metadata["device"]["serial"], "one")

    def test_start_is_idempotent_and_returns_independent_metadata(self):
        capture, sdk, metadata = self.capture()
        metadata["device"]["serial"] = "changed"
        self.assertEqual(capture.start()["device"]["serial"], "one")
        self.assertEqual(len(sdk.pipelines), 1)
        self.assertEqual(sdk.pipelines[0].start_calls, 1)

    def test_failed_start_and_failed_profile_validation_release_pipeline(self):
        for fault in ("start", "format"):
            with self.subTest(fault=fault):
                sdk = FakeSDK()
                sdk.start_error = fault == "start"
                sdk.forced_format = "unexpected" if fault == "format" else None
                capture = RealSenseCapture({}, sdk=sdk)
                with self.assertRaises(RuntimeError):
                    capture.start()
                self.assertEqual(sdk.pipelines[0].stop_calls, 1)
                capture.close()
                self.assertEqual(sdk.pipelines[0].stop_calls, 1)
                with self.assertRaises(RuntimeError):
                    capture.read()

    def test_global_option_unsupported_or_failed_does_not_claim_global_frames(self):
        device = FakeDevice(sensors=[FakeSensor(False), FakeSensor(True, True)])
        capture, sdk, metadata = self.capture(mode="rgb", sdk=FakeSDK([device]))
        self.assertFalse(metadata["global_time_options"][0]["supported"])
        self.assertIn("error", metadata["global_time_options"][1])
        self.enqueue(sdk, self.clock.frame(domain="hardware_clock"))
        result = capture.read()[0]
        self.assertEqual(result.timestamp_source, "pc_received_fallback")
        self.assertFalse(result.metadata["timestamp_mapping_valid"])

    def test_global_clock_can_be_disabled_explicitly(self):
        _, sdk, metadata = self.capture(config={"global_time_enabled": False})
        self.assertTrue(all(sensor.settings == [("global_time_enabled", 0.)] for sensor in sdk.devices[0].sensors))
        self.assertTrue(all(row["enabled"] is False for row in metadata["global_time_options"]))

    def test_global_and_system_time_use_wall_to_monotonic_mapping(self):
        for domain in ("global_time", "system_time"):
            with self.subTest(domain=domain):
                capture, sdk, _ = self.capture(mode="rgb")
                self.enqueue(sdk, self.clock.frame(age_ms=20, domain=domain))
                result = capture.read()[0]
                self.assertEqual(result.timestamp_ns, self.clock.mono - 20_000_000)
                self.assertEqual(result.pc_received_ns, self.clock.mono)
                self.assertEqual(result.timestamp_source, f"sdk_{domain}_to_pc_monotonic")
                self.assertTrue(result.metadata["timestamp_mapping_valid"])
                self.assertIsNone(result.metadata["timestamp_accuracy_bound_ns"])

    def test_rgb_depth_keep_independent_frame_times_and_exposure_metadata_without_correction(self):
        capture, sdk, _ = self.capture()
        raw = {"sensor_timestamp": 80, "frame_timestamp": 100, "actual_exposure": 40,
               "backend_timestamp": 120, "time_of_arrival": 99, "actual_fps": 30000}
        self.enqueue(sdk, self.clock.frame(number=7, age_ms=20, raw=raw),
                     self.clock.frame("depth", number=9, age_ms=15))
        rgb, depth = capture.read()
        self.assertEqual((rgb.frame_number, depth.frame_number), (7, 9))
        self.assertEqual(depth.timestamp_ns - rgb.timestamp_ns, 5_000_000)
        self.assertEqual(rgb.metadata["raw_frame_metadata"]["sensor_timestamp_us"], 80)
        self.assertEqual(rgb.metadata["raw_frame_metadata"]["frame_timestamp_us"], 100)
        self.assertEqual(rgb.timestamp_ns, self.clock.mono - 20_000_000)
        self.assertIn("not corrected", rgb.metadata["timestamp_event"])
        json.dumps(rgb.metadata, allow_nan=False)

    def test_hardware_time_falls_back_without_subtracting_monotonic_clock(self):
        capture, sdk, _ = self.capture(mode="depth")
        self.enqueue(sdk, depth=FakeFrame("depth", timestamp_ms=123., domain="hardware_clock"))
        result = capture.read()[0]
        self.assertEqual(result.device_timestamp_ms, 123.)
        self.assertEqual(result.timestamp_ns, self.clock.mono)
        self.assertIn("no_device_to_host_clock_mapping", result.metadata["timestamp_uncertainty_reasons"])

    def test_backend_metadata_retains_native_value_without_assuming_units_or_affecting_mapping(self):
        capture, sdk, started = self.capture(mode="rgb")
        native_backend = 1793454434635
        self.enqueue(sdk, self.clock.frame(raw={"backend_timestamp": native_backend,
                                               "actual_fps": 30000}))
        result = capture.read()[0]
        raw = result.metadata["raw_frame_metadata"]
        self.assertNotIn("backend_timestamp_us", raw)
        self.assertEqual(raw["backend_timestamp_sdk_native"], native_backend)
        self.assertEqual(raw["actual_fps_x1000"], 30000)
        self.assertEqual(result.timestamp_ns, self.clock.mono - 20_000_000)
        notes = result.metadata["raw_frame_metadata_notes"]
        self.assertFalse(notes["raw_values_used_for_timestamp_mapping"])
        self.assertIn("unit is not assumed", notes["backend_timestamp_sdk_native"])
        self.assertIn("multiplied by 1000", notes["actual_fps_x1000"])
        self.assertIn("/v2.59.1/", notes["units_documentation"])
        self.assertEqual(started["raw_frame_metadata_notes"], notes)

    def test_wall_clock_jump_creates_segment_then_valid_mapping_recovers(self):
        capture, sdk, _ = self.capture(mode="rgb")
        self.enqueue(sdk, self.clock.frame())
        first = capture.read()[0]
        self.clock.advance(wall_jump_ms=2000)
        self.enqueue(sdk, self.clock.frame(number=2))
        second = capture.read()[0]
        self.assertEqual(second.timestamp_source, "pc_received_fallback")
        self.assertIn("host_wall_clock_jump", second.metadata["timestamp_uncertainty_reasons"])
        self.assertGreater(second.metadata["timestamp_segment"], first.metadata["timestamp_segment"])
        self.clock.advance()
        self.enqueue(sdk, self.clock.frame(number=3))
        third = capture.read()[0]
        self.assertTrue(third.metadata["timestamp_mapping_valid"])
        self.assertEqual(third.metadata["timestamp_segment"], second.metadata["timestamp_segment"])

    def test_domain_switch_falls_back_once_without_poisoning_later_mapped_times(self):
        capture, sdk, _ = self.capture(mode="rgb")
        self.enqueue(sdk, self.clock.frame(domain="hardware_clock"))
        capture.read()
        self.clock.advance()
        self.enqueue(sdk, self.clock.frame(number=2, age_ms=50))
        transition = capture.read()[0]
        self.assertIn("timestamp_domain_changed", transition.metadata["timestamp_uncertainty_reasons"])
        self.assertEqual(transition.timestamp_source, "pc_received_fallback")
        self.clock.advance()
        self.enqueue(sdk, self.clock.frame(number=3, age_ms=50))
        resumed = capture.read()[0]
        self.assertTrue(resumed.metadata["timestamp_mapping_valid"])
        self.assertGreater(resumed.metadata["timestamp_segment"], transition.metadata["timestamp_segment"])
        self.assertIn("mapping_resumed_before_previous_arrival_fallback", resumed.metadata["timestamp_uncertainty_reasons"])

    def test_device_timestamp_backwards_starts_segment_and_recovers(self):
        capture, sdk, _ = self.capture(mode="rgb")
        first_frame = self.clock.frame()
        self.enqueue(sdk, first_frame)
        first = capture.read()[0]
        self.clock.advance()
        self.enqueue(sdk, FakeFrame(number=2, timestamp_ms=first_frame.timestamp - 1))
        second = capture.read()[0]
        self.assertIn("device_timestamp_not_increasing", second.metadata["timestamp_uncertainty_reasons"])
        self.assertGreater(second.metadata["timestamp_segment"], first.metadata["timestamp_segment"])
        self.clock.advance()
        self.enqueue(sdk, self.clock.frame(number=3))
        self.assertTrue(capture.read()[0].metadata["timestamp_mapping_valid"])

    def test_frame_counter_reset_is_explicit_even_when_timestamp_increases(self):
        capture, sdk, _ = self.capture(mode="rgb")
        self.enqueue(sdk, self.clock.frame(number=20))
        capture.read()
        self.clock.advance()
        self.enqueue(sdk, self.clock.frame(number=1))
        result = capture.read()[0]
        self.assertIn("frame_counter_reset", result.metadata["timestamp_uncertainty_reasons"])
        self.assertEqual(result.metadata["timestamp_segment"], 1)

    def test_invalid_or_future_timestamp_is_explicit_arrival_fallback(self):
        for timestamp in (float("nan"), self.clock.wall / 1e6 + 1000):
            with self.subTest(timestamp=timestamp):
                capture, sdk, _ = self.capture(mode="rgb")
                self.enqueue(sdk, FakeFrame(timestamp_ms=timestamp))
                result = capture.read()[0]
                self.assertEqual(result.timestamp_source, "pc_received_fallback")
                self.assertFalse(result.metadata["timestamp_mapping_valid"])
                json.dumps({"device_timestamp_ms": result.device_timestamp_ms, "metadata": result.metadata}, allow_nan=False)

    def test_slow_clock_pair_is_not_reported_as_a_valid_mapping(self):
        capture, sdk, _ = self.capture(mode="rgb")
        self.enqueue(sdk, self.clock.frame())
        with patch("teleop_toolkit.realsense_capture.time.monotonic_ns",
                   side_effect=[self.clock.mono, self.clock.mono + 3_000_000, self.clock.mono + 4_000_000]):
            result = capture.read()[0]
        self.assertIn("host_clock_pair_too_wide", result.metadata["timestamp_uncertainty_reasons"])
        self.assertEqual(result.timestamp_source, "pc_received_fallback")
        self.assertEqual(result.metadata["pc_available_ns"], self.clock.mono + 4_000_000)

    def test_reused_frames_are_deduplicated_per_stream(self):
        capture, sdk, _ = self.capture()
        rgb = self.clock.frame()
        self.enqueue(sdk, rgb, self.clock.frame("depth"))
        self.assertEqual(len(capture.read()), 2)
        self.clock.advance()
        self.enqueue(sdk, rgb, self.clock.frame("depth", number=2))
        self.assertEqual([frame.stream for frame in capture.read()], ["depth"])

    def test_image_buffers_are_owned_and_invalid_images_are_rejected(self):
        capture, sdk, _ = self.capture(mode="rgb")
        frame = self.clock.frame()
        self.enqueue(sdk, frame)
        result = capture.read()[0]
        frame.image[:] = 0
        self.assertEqual(int(result.image[0, 0, 0]), 10)
        bad = self.clock.frame(number=2)
        bad.image = np.zeros((1, 2), dtype=np.uint8)
        self.enqueue(sdk, bad)
        with self.assertRaisesRegex(RuntimeError, "BGR"):
            capture.read()

    def test_timeout_and_missing_selected_frames_are_empty_and_close_is_idempotent(self):
        capture, sdk, _ = self.capture(mode="rgb")
        self.assertEqual(capture.read(75), [])
        self.assertEqual(sdk.pipelines[-1].last_timeout, 75)
        self.enqueue(sdk)
        self.assertEqual(capture.read(), [])
        capture.close()
        capture.close()
        self.assertEqual(sdk.pipelines[-1].stop_calls, 1)
        with self.assertRaises(RuntimeError):
            capture.read()

    def test_restart_clears_clock_state_and_increments_capture_generation(self):
        capture, sdk, _ = self.capture(mode="rgb")
        self.enqueue(sdk, self.clock.frame(number=20))
        capture.read()
        capture.close()
        self.clock.advance(wall_jump_ms=2000)
        metadata = capture.start()
        self.enqueue(sdk, self.clock.frame(number=1))
        result = capture.read()[0]
        self.assertEqual(metadata["capture_generation"], 2)
        self.assertEqual(result.metadata["capture_generation"], 2)
        self.assertEqual(result.metadata["timestamp_segment"], 0)
        self.assertTrue(result.metadata["timestamp_mapping_valid"])


if __name__ == "__main__":
    unittest.main()
