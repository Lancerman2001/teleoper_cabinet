"""One explicitly selected D435/D435i, without robot or recording controls.

RealSense timestamps describe frame time, not necessarily exposure time.  The
SDK's global clock is an OS wall clock; it is never directly compared with the
PC monotonic clock.  Raw exposure metadata is retained for later calibration.
"""
from __future__ import annotations

from copy import deepcopy
from dataclasses import dataclass
import importlib
import math
import re
import time

import numpy as np


_RAW_METADATA_NOTES = {
    "backend_timestamp_sdk_native": "Unconverted SDK-native value; its unit is not assumed.",
    "time_of_arrival_sdk_native": "Unconverted SDK-native value; its unit is not assumed.",
    "actual_fps_x1000": "Raw SDK value; the SDK header defines actual_fps as fps multiplied by 1000.",
    "raw_values_used_for_timestamp_mapping": False,
    "units_documentation": "https://github.com/realsenseai/librealsense/blob/v2.59.1/include/librealsense2/h/rs_frame.h#L25-L38",
}


@dataclass
class CameraFrame:
    stream: str
    image: np.ndarray
    frame_number: int
    device_timestamp_ms: float | None
    timestamp_domain: str
    pc_received_ns: int
    timestamp_ns: int
    timestamp_source: str
    metadata: dict
    camera_id: str | None = None


def _positive_integer(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, np.integer)) or value <= 0:
        raise ValueError(f"{name} must be a positive integer")
    return int(value)


def _positive_float(value, name):
    if isinstance(value, bool):
        raise ValueError(f"{name} must be finite and positive")
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise ValueError(f"{name} must be finite and positive")
    return number


def _enum_name(value):
    return str(value).rsplit(".", 1)[-1].lower()


def _device_info(device, sdk, name, *, required=False):
    key = getattr(sdk.camera_info, name, None)
    if key is None:
        if required:
            raise RuntimeError(f"RealSense SDK has no {name} device-info field")
        return None
    try:
        if hasattr(device, "supports") and not device.supports(key):
            raise RuntimeError(f"Device has no {name}")
        return str(device.get_info(key))
    except Exception:
        if required:
            raise
        return None


def _supported_model(name):
    # Restrict selection to these two models, including the Linux USB name.
    compact = re.sub(r"[^a-z0-9]", "", name.lower())
    return bool(re.search(r"(?:d435i?|depthcamera435i?)$", compact))


class RealSenseCapture:
    """Lazy SDK loading; only start() opens the explicitly selected camera.

    ``config`` is flat: serial (optional), width/height/fps, global_time_enabled,
    clock_jump_threshold_ms and max_timestamp_future_ms.  Other recorder options
    may coexist in that dictionary.  read() owns its returned image buffers.
    """

    def __init__(self, config, mode="rgbd", sdk=None):
        if mode not in ("rgb", "depth", "rgbd"):
            raise ValueError("mode must be rgb, depth or rgbd")
        self.config = dict(config)
        self.mode = mode
        self.width = _positive_integer(self.config.get("width", 640), "width")
        self.height = _positive_integer(self.config.get("height", 480), "height")
        self.fps = _positive_integer(self.config.get("fps", 30), "fps")
        serial = self.config.get("serial")
        if serial is not None and not isinstance(serial, str):
            raise ValueError("serial must be a string or null")
        self.serial = (serial or "").strip()
        self.global_time_enabled = self.config.get("global_time_enabled", True)
        if not isinstance(self.global_time_enabled, bool):
            raise ValueError("global_time_enabled must be boolean")
        self.clock_jump_threshold_ns = round(_positive_float(
            self.config.get("clock_jump_threshold_ms", 50), "clock_jump_threshold_ms") * 1e6)
        self.max_future_ns = round(_positive_float(
            self.config.get("max_timestamp_future_ms", 100), "max_timestamp_future_ms") * 1e6)
        self._sdk = sdk
        self._pipeline = None
        self._context = None
        self._metadata = None
        self._generation = 0
        self._clock_offset_ns = None
        self._clock_epoch = 0
        self._streams = {}

    def _select_device(self):
        sdk = self._sdk
        self._context = sdk.context()
        supported = []
        for device in self._context.query_devices():
            name = _device_info(device, sdk, "name") or ""
            if _supported_model(name):
                serial = _device_info(device, sdk, "serial_number", required=True)
                supported.append((device, name, serial))
        if self.serial:
            matches = [item for item in supported if item[2] == self.serial]
            if len(matches) != 1:
                raise RuntimeError("Requested serial does not identify exactly one supported D435/D435i")
            return matches[0]
        if len(supported) != 1:
            raise RuntimeError("Set serial explicitly: exactly one supported D435/D435i is required")
        return supported[0]

    def _configure_global_time(self, device):
        sdk = self._sdk
        option = getattr(sdk.option, "global_time_enabled", None)
        results = []
        for sensor in device.query_sensors():
            row = {"name": _device_info(sensor, sdk, "name"), "supported": False,
                   "requested": self.global_time_enabled, "enabled": None}
            try:
                row["supported"] = bool(option is not None and sensor.supports(option))
                if row["supported"]:
                    sensor.set_option(option, float(self.global_time_enabled))
                    row["enabled"] = bool(sensor.get_option(option))
            except Exception as exc:
                # Global time is optional. Each frame's actual domain is checked.
                row["error"] = str(exc)
            results.append(row)
        return results

    @staticmethod
    def _profile_metadata(profile):
        video = profile.as_video_stream_profile()
        intrinsic = video.get_intrinsics()
        return {
            "width": int(video.width()), "height": int(video.height()),
            "fps": int(video.fps()), "format": _enum_name(video.format()),
            "intrinsics": {"width": int(intrinsic.width), "height": int(intrinsic.height),
                           "fx": float(intrinsic.fx), "fy": float(intrinsic.fy),
                           "ppx": float(intrinsic.ppx), "ppy": float(intrinsic.ppy),
                           "model": _enum_name(intrinsic.model),
                           "coeffs": [float(value) for value in intrinsic.coeffs]},
        }

    def start(self):
        if self._pipeline is not None and self._metadata is not None:
            return deepcopy(self._metadata)
        if self._sdk is None:
            self._sdk = importlib.import_module("pyrealsense2")
        sdk = self._sdk
        try:
            device, model, serial = self._select_device()
            global_options = self._configure_global_time(device)
            config = sdk.config()
            config.enable_device(serial)
            if self.mode in ("rgb", "rgbd"):
                config.enable_stream(sdk.stream.color, self.width, self.height, sdk.format.bgr8, self.fps)
            if self.mode in ("depth", "rgbd"):
                config.enable_stream(sdk.stream.depth, self.width, self.height, sdk.format.z16, self.fps)
            self._pipeline = sdk.pipeline(self._context)
            profile = self._pipeline.start(config)
            # Verify the selected serial and actual formats after negotiation.
            actual_device = profile.get_device()
            if _device_info(actual_device, sdk, "serial_number", required=True) != serial:
                raise RuntimeError("RealSense started a different camera serial")
            streams = {}
            profiles = {}
            for name, kind, expected in (("rgb", sdk.stream.color, sdk.format.bgr8),
                                         ("depth", sdk.stream.depth, sdk.format.z16)):
                if name == "rgb" and self.mode == "depth" or name == "depth" and self.mode == "rgb":
                    continue
                stream_profile = profile.get_stream(kind)
                if stream_profile.format() != expected:
                    raise RuntimeError(f"Unexpected RealSense {name} stream format")
                streams[name] = self._profile_metadata(stream_profile)
                profiles[name] = stream_profile
            metadata = {
                "backend": "realsense", "mode": self.mode, "sdk_version": getattr(sdk, "__version__", None),
                "device": {"serial": serial, "model": model,
                           "firmware": _device_info(actual_device, sdk, "firmware_version"),
                           "usb_type": _device_info(actual_device, sdk, "usb_type_descriptor")},
                "requested_profile": {"width": self.width, "height": self.height, "fps": self.fps},
                "streams": streams, "global_time_options": global_options,
                "depth_scale_m": None, "depth_to_rgb_extrinsics": None,
                "alignment_enabled": False, "filters_enabled": False, "pointcloud_enabled": False,
                "hardware_synchronized": False,
                "timestamp_basis": "PC monotonic estimate; original SDK time and domain retained",
                "timestamp_event": "SDK frame time, not exposure center; exposure metadata is separate",
                "timestamp_accuracy_bound_ns": None,
                "raw_frame_metadata_notes": dict(_RAW_METADATA_NOTES),
            }
            if "depth" in profiles:
                scale = float(actual_device.first_depth_sensor().get_depth_scale())
                if not math.isfinite(scale) or scale <= 0:
                    raise RuntimeError("Invalid RealSense depth scale")
                metadata["depth_scale_m"] = scale
            if self.mode == "rgbd":
                extrinsic = profiles["depth"].get_extrinsics_to(profiles["rgb"])
                metadata["depth_to_rgb_extrinsics"] = {
                    "rotation": [float(value) for value in extrinsic.rotation],
                    "translation_m": [float(value) for value in extrinsic.translation],
                }
            self._generation += 1
            metadata["capture_generation"] = self._generation
            self._streams = {}
            self._clock_offset_ns = None
            self._clock_epoch = 0
            self._metadata = metadata
            return deepcopy(metadata)
        except BaseException:
            # Even a partial/failed pipeline.start may own native resources.
            try:
                self.close()
            except Exception:
                pass
            raise

    def _clock_anchor(self):
        before = time.monotonic_ns()
        wall = time.time_ns()
        after = time.monotonic_ns()
        if after < before:
            raise RuntimeError("PC monotonic clock moved backwards")
        midpoint = (before + after) // 2
        offset = midpoint - wall
        jumped = (self._clock_offset_ns is not None and
                  abs(offset - self._clock_offset_ns) > self.clock_jump_threshold_ns)
        if jumped:
            self._clock_epoch += 1
        self._clock_offset_ns = offset
        return {"wall_ns": wall, "monotonic_ns": midpoint, "received_ns": after,
                "pair_interval_ns": after - before, "offset_ns": offset,
                "clock_epoch": self._clock_epoch, "clock_jump": jumped}

    def _frame_timestamp(self, stream, number, timestamp_ms, domain, anchor):
        previous = self._streams.get(stream)
        segment = previous["segment"] if previous else 0
        reasons = []
        boundaries = []
        if previous:
            if previous["domain"] != domain:
                reasons.append("timestamp_domain_changed")
            if previous["clock_epoch"] != anchor["clock_epoch"]:
                reasons.append("host_wall_clock_jump")
            if number < previous["number"]:
                reasons.append("frame_counter_reset")
            if (domain == previous["domain"] and timestamp_ms is not None and
                    previous["device_ms"] is not None and timestamp_ms <= previous["device_ms"]):
                reasons.append("device_timestamp_not_increasing")
        if reasons:
            segment += 1
        if anchor["clock_jump"] and "host_wall_clock_jump" not in reasons:
            reasons.append("host_wall_clock_jump")
        if anchor["pair_interval_ns"] > 2_000_000:
            reasons.append("host_clock_pair_too_wide")
        converted = None
        if timestamp_ms is None:
            reasons.append("invalid_device_timestamp")
        elif domain in ("global_time", "system_time"):
            converted = round(timestamp_ms * 1e6) + anchor["offset_ns"]
            if converted < 0 or converted > anchor["received_ns"] + self.max_future_ns:
                reasons.append("mapped_timestamp_out_of_range")
            if (previous and previous["mapping_valid"] and previous["domain"] == domain and
                    previous["clock_epoch"] == anchor["clock_epoch"] and
                    converted < previous["timestamp_ns"]):
                reasons.append("mapped_timestamp_moved_backwards")
        else:
            reasons.append("no_device_to_host_clock_mapping")
        if converted is not None and not reasons:
            estimated = converted
            source = f"sdk_{domain}_to_pc_monotonic"
            mapping_valid = True
            if previous and not previous["mapping_valid"] and estimated < previous["timestamp_ns"]:
                # Arrival includes transport delay. Resuming an event-time mapping
                # can precede the last arrival estimate; mark a new segment, rather
                # than repeatedly rejecting every following, otherwise valid frame.
                segment += 1
                boundaries.append("mapping_resumed_before_previous_arrival_fallback")
        else:
            estimated = anchor["received_ns"]
            source = "pc_received_fallback"
            mapping_valid = False
        # Segments separate discontinuities; do not hide a bad clock by smoothing.
        if previous and segment == previous["segment"] and any(reason in reasons for reason in (
                "mapped_timestamp_moved_backwards", "mapped_timestamp_out_of_range")):
            segment += 1
        self._streams[stream] = {"number": number, "device_ms": timestamp_ms, "domain": domain,
                                 "timestamp_ns": estimated, "segment": segment,
                                 "clock_epoch": anchor["clock_epoch"], "mapping_valid": mapping_valid}
        return estimated, source, {
            "timestamp_segment": segment, "capture_generation": self._generation,
            "timestamp_mapping_valid": mapping_valid,
            "timestamp_uncertain": True,
            "timestamp_accuracy_bound_ns": None,
            "timestamp_uncertainty_reasons": reasons + boundaries or ["sdk_clock_fit_accuracy_not_measured"],
            "timestamp_event": "SDK frame time; not corrected to exposure center",
            "clock_anchor_wall_ns": anchor["wall_ns"],
            "clock_anchor_monotonic_ns": anchor["monotonic_ns"],
            "clock_anchor_interval_ns": anchor["pair_interval_ns"],
            "estimated_delivery_delay_ns": anchor["received_ns"] - estimated,
        }

    def _raw_metadata(self, frame):
        values = {}
        enum = getattr(self._sdk, "frame_metadata_value", None)
        for name, output in (("frame_timestamp", "frame_timestamp_us"),
                             ("sensor_timestamp", "sensor_timestamp_us"),
                             ("actual_exposure", "actual_exposure_us"),
                             ("backend_timestamp", "backend_timestamp_sdk_native"),
                             ("time_of_arrival", "time_of_arrival_sdk_native"),
                             ("frame_counter", "frame_counter"), ("actual_fps", "actual_fps_x1000"),
                             ("auto_exposure", "auto_exposure")):
            key = getattr(enum, name, None)
            if key is not None and frame.supports_frame_metadata(key):
                value = frame.get_frame_metadata(key)
                if isinstance(value, np.generic):
                    value = value.item()
                values[output] = value
        return values

    def read(self, timeout_ms=100):
        if self._pipeline is None or self._metadata is None:
            raise RuntimeError("RealSenseCapture.start() is required before read()")
        timeout_ms = _positive_integer(timeout_ms, "timeout_ms")
        available, frames = self._pipeline.try_wait_for_frames(timeout_ms)
        if not available:
            return []
        anchor = self._clock_anchor()
        results = []
        for stream in ("rgb", "depth"):
            if stream not in self._metadata["streams"]:
                continue
            frame = frames.get_color_frame() if stream == "rgb" else frames.get_depth_frame()
            if not frame:
                continue
            number = int(frame.get_frame_number())
            raw_timestamp = float(frame.get_timestamp())
            timestamp = raw_timestamp if math.isfinite(raw_timestamp) else None
            domain = _enum_name(frame.get_frame_timestamp_domain())
            previous = self._streams.get(stream)
            if (previous and previous["number"] == number and previous["device_ms"] == timestamp
                    and previous["domain"] == domain):
                # A frameset may reuse one stream while the other produces a frame.
                continue
            image = np.asanyarray(frame.get_data()).copy()
            if stream == "rgb" and (image.dtype != np.uint8 or image.ndim != 3 or image.shape[2] != 3):
                raise RuntimeError("RealSense RGB frame is not uint8 BGR")
            if stream == "depth" and (image.dtype != np.uint16 or image.ndim != 2):
                raise RuntimeError("RealSense depth frame is not native uint16 Z16")
            profile = self._metadata["streams"][stream]
            if image.shape[:2] != (profile["height"], profile["width"]):
                raise RuntimeError(f"RealSense {stream} frame dimensions disagree with its actual profile")
            estimated, source, metadata = self._frame_timestamp(stream, number, timestamp, domain, anchor)
            metadata["raw_frame_metadata"] = self._raw_metadata(frame)
            metadata["raw_frame_metadata_notes"] = dict(_RAW_METADATA_NOTES)
            metadata["image_encoding"] = "bgr8" if stream == "rgb" else "z16"
            metadata["pc_available_ns"] = time.monotonic_ns()
            metadata["exposure_center_available"] = "sensor_timestamp_us" in metadata["raw_frame_metadata"]
            metadata["exposure_time_corrected"] = False
            results.append(CameraFrame(stream, image, number, timestamp, domain,
                                       anchor["received_ns"], estimated, source, metadata))
        return results

    def close(self):
        pipeline = self._pipeline
        self._pipeline = None
        self._context = None
        self._metadata = None
        self._streams = {}
        self._clock_offset_ns = None
        if pipeline is not None:
            pipeline.stop()
