"""Lazy, guarded SDK adapters. Importing this module does not open devices.

The RealMan SDK owns its offline algorithm settings process-wide. This adapter
uses one algorithm instance in the control thread; do not create a second Algo
instance or change active controller frames during a running session.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import importlib
import socket
import threading
import time
from typing import Any

import numpy as np

from .math3d import Pose, angle_between, pose_from_controller
from .errors import RearmEvidenceExpired
from .gripper_opening import CLOSED_OPENING, MAX_OPENING, closed_zero_offset, opening_from_feedback
from .stop_monitor import MAX_STOP_CONFIRMATION_TIMEOUT_S


class InputUnavailable(ValueError):
    """No usable controller pose; numeric checks do not establish tracking."""


@dataclass
class XRFrame:
    timestamp_ns: int
    right_pose: np.ndarray
    right_grip: float
    right_trigger: float
    right_a: bool = False
    right_b: bool = False
    left_grip: float = 0.0
    left_trigger: float = 0.0
    left_x: bool = False
    left_y: bool = False
    left_controls_valid: bool = False
    pc_read_started_ns: int | None = None
    pc_read_finished_ns: int | None = None


@dataclass
class RobotSnapshot:
    joint_deg: np.ndarray
    pose: Pose
    gripper: dict
    read_started_ns: int
    read_finished_ns: int
    execution_status: dict | None = None
    joint_read_started_ns: int | None = None
    joint_read_finished_ns: int | None = None


def _vector(value: Any, size: int, label: str) -> np.ndarray:
    try:
        result = np.asarray(value, dtype=float).reshape(-1)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{label} must contain {size} finite numbers") from exc
    if result.size != size or not np.all(np.isfinite(result)):
        raise ValueError(f"{label} must contain {size} finite numbers")
    return result.copy()


def _read_result(result: Any, name: str) -> Any:
    if not isinstance(result, (tuple, list)) or len(result) != 2:
        raise RuntimeError(f"{name} returned malformed result: {result!r}")
    code, value = result
    if code != 0:
        raise RuntimeError(f"{name} failed: SDK return code {code}")
    return value


class XrSource:
    """Controller source. No source is opened until connect()."""

    def __init__(self, *, sdk: Any = None):
        self._sdk = sdk
        self.connected = False

    def connect(self) -> None:
        if self.connected:
            raise RuntimeError("XR source is already connected")
        if self._sdk is None:
            self._sdk = importlib.import_module("xrobotoolkit_sdk")
        self._sdk.init()
        self.connected = True

    def read(self) -> XRFrame:
        if not self.connected:
            raise RuntimeError("XR source is not connected")
        started_ns = time.monotonic_ns()
        # SDK getters are separate cached reads, not an atomic sensor sample.
        raw_pose = self._sdk.get_right_controller_pose()
        raw_grip = self._sdk.get_right_grip()
        raw_trigger = self._sdk.get_right_trigger()
        right_a = bool(self._sdk.get_A_button())
        right_b = bool(self._sdk.get_B_button())
        raw_timestamp = self._sdk.get_time_stamp_ns()
        try:
            pose = _vector(raw_pose, 7, "XR pose")
            grip, trigger = float(raw_grip), float(raw_trigger)
            timestamp = int(raw_timestamp)
            if not np.isfinite(grip) or not np.isfinite(trigger):
                raise ValueError("non-finite XR controls")
            if not 0 <= grip <= 1 or not 0 <= trigger <= 1:
                raise ValueError("Grip/Trigger values outside [0,1]")
            norm = float(np.linalg.norm(pose[3:]))
            if not np.isfinite(norm) or norm < 1e-9 or timestamp <= 0:
                raise ValueError("XR quaternion/time is unavailable")
            pose[3:] /= norm
            if np.allclose(pose[:3], 0, atol=1e-9, rtol=0) and np.allclose(
                pose[3:], [0, 0, 0, np.sign(pose[6])], atol=1e-9, rtol=0
            ):
                raise ValueError("default-like origin/identity pose; confirm controller is tracked")
        except (ValueError, TypeError, OverflowError) as exc:
            raise InputUnavailable(str(exc)) from exc
        return XRFrame(timestamp, pose, grip, trigger, right_a, right_b,
                       pc_read_started_ns=started_ns, pc_read_finished_ns=time.monotonic_ns())

    def refresh(self, frame: XRFrame, *, grip_threshold: float) -> XRFrame:
        """Refresh pose after a blocking feedback read, preserving button edges.

        If an already observed discrete control changes, process the original
        frame this tick so its A/B/Trigger edge is not lost. A newly observed
        Grip release always takes priority; a timestamp regression invalidates
        tracking even if the regressed value exceeds the last processed stamp.
        """
        latest = self.read()
        if latest.timestamp_ns < frame.timestamp_ns:
            raise InputUnavailable("XR timestamp regressed during feedback read")
        if latest.right_grip < grip_threshold <= frame.right_grip:
            return latest
        if (latest.timestamp_ns == frame.timestamp_ns
                or (latest.right_a, latest.right_b, latest.right_trigger,
                    latest.right_grip >= grip_threshold) !=
                   (frame.right_a, frame.right_b, frame.right_trigger,
                    frame.right_grip >= grip_threshold)):
            return frame
        return latest

    def read_left_controls(self, *, for_return_home=False) -> dict:
        """Read recording buttons without requiring either controller's pose.

        The SDK exposes cached getters rather than an atomic input sample. A
        forward timestamp change can be retried in the return-to-home path.
        An unchanged timestamp only establishes a consistent cache read.
        Existing right-controller reads deliberately do not call this method.
        """
        if not self.connected:
            raise RuntimeError("XR source is not connected")
        result = {"timestamp_ns": 0, "pc_read_ns": 0, "pc_read_started_ns": time.monotonic_ns(), "valid": False,
                  "stream_timestamp_ns": 0, "stream_pc_read_ns": 0,
                  "grip": 0.0, "trigger": 0.0, "x": False, "y": False}
        try:
            attempts = 3 if for_return_home else 1
            previous_after = None
            for _ in range(attempts):
                before = self._sdk.get_time_stamp_ns()
                if isinstance(before, (int, np.integer)) and not isinstance(before, (bool, np.bool_)):
                    result["stream_timestamp_ns"] = int(before)
                raw_grip = self._sdk.get_left_grip()
                raw_trigger = self._sdk.get_left_trigger()
                raw_x = self._sdk.get_X_button()
                raw_y = self._sdk.get_Y_button()
                raw_pose = None
                if for_return_home:
                    try:
                        raw_pose = self._sdk.get_left_controller_pose()
                    except (AttributeError, RuntimeError, ValueError):
                        pass
                after = self._sdk.get_time_stamp_ns()
                if isinstance(after, (int, np.integer)) and not isinstance(after, (bool, np.bool_)):
                    result["stream_timestamp_ns"] = int(after)
                for stamp in (before, after):
                    if (isinstance(stamp, (bool, np.bool_))
                            or not isinstance(stamp, (int, np.integer)) or stamp <= 0):
                        raise ValueError("Left controls SDK timestamp must be a positive integer")
                result["timestamp_ns"] = int(after)
                if after < before or previous_after is not None and before < previous_after:
                    raise ValueError("Left controls SDK timestamp regressed")
                if before == after:
                    break
                previous_after = after
            else:
                if for_return_home:
                    result["coherence_miss"] = True
                raise ValueError("SDK timestamp changed during left controls read")
            if raw_pose is not None:
                try:
                    pose = _vector(raw_pose, 7, "left XR pose")
                    if (np.linalg.norm(pose[3:]) > 1e-9
                            and not np.allclose(pose[:3], 0, atol=1e-9, rtol=0)):
                        result["return_home_pose"] = tuple(pose.tolist())
                except ValueError:
                    pass
            controls = []
            for value in (raw_grip, raw_trigger):
                if (isinstance(value, (bool, np.bool_))
                        or not isinstance(value, (int, float, np.integer, np.floating))
                        or not np.isfinite(value) or not 0 <= value <= 1):
                    raise ValueError("Left Grip/Trigger values must be finite numbers in [0,1]")
                controls.append(float(value))
            for value in (raw_x, raw_y):
                if not isinstance(value, (bool, np.bool_, int, np.integer)) or value not in (0, 1):
                    raise ValueError("Left X/Y button values must be booleans or integers 0/1")
            result.update(valid=True, grip=controls[0], trigger=controls[1],
                          x=bool(raw_x), y=bool(raw_y))
        except Exception as exc:
            # Recording input failures must not alter the independent right-hand
            # control path or turn a malformed button value into a press.
            result["error"] = f"{type(exc).__name__}: {exc}"
        finally:
            received = time.monotonic_ns()
            result["pc_read_ns"] = result["stream_pc_read_ns"] = received
            result["pc_read_finished_ns"] = received
        return result

    def read_motion_controls(self) -> dict:
        """Read optional fine-control axes without altering the pose input path.

        Cached getters are not one atomic SDK packet. Only a read bracketed by
        the same positive SDK timestamp is valid. A forward timestamp change
        permits at most two immediate retries of the complete read; malformed
        input or a timestamp regression never retries. A caller must additionally
        check timestamp progression, age, real button release and stick neutral
        before authorizing motion; zero axes alone do not establish readiness.
        Missing or malformed optional getters invalidate this sample rather
        than failing the independent coarse-control or recording adapters.
        """
        if not self.connected:
            raise RuntimeError("XR source is not connected")
        result = {"timestamp_ns": 0, "pc_read_ns": 0, "valid": False,
                  "stream_timestamp_ns": 0, "stream_pc_read_ns": 0,
                  "right_axis": None, "left_axis": None, "left_y": None,
                  "read_attempts": 0, "coherence_retries": 0}
        try:
            previous_after = None
            for attempt in range(1, 4):
                result.update(read_attempts=attempt, coherence_retries=attempt-1)
                before = self._sdk.get_time_stamp_ns()
                if isinstance(before, (int, np.integer)) and not isinstance(before, (bool, np.bool_)):
                    result["stream_timestamp_ns"] = int(before)
                if (isinstance(before, (bool, np.bool_))
                        or not isinstance(before, (int, np.integer)) or before <= 0):
                    raise ValueError("Motion controls SDK timestamp must be a positive integer")
                if previous_after is not None and before < previous_after:
                    raise ValueError("Motion controls SDK timestamp regressed between read attempts")
                right_axis = self._sdk.get_right_axis()
                left_axis = self._sdk.get_left_axis()
                left_y = self._sdk.get_Y_button()
                after = self._sdk.get_time_stamp_ns()
                if isinstance(after, (int, np.integer)) and not isinstance(after, (bool, np.bool_)):
                    result["stream_timestamp_ns"] = int(after)
                if (isinstance(after, (bool, np.bool_))
                        or not isinstance(after, (int, np.integer)) or after <= 0):
                    raise ValueError("Motion controls SDK timestamp must be a positive integer")
                result["timestamp_ns"] = int(after)
                if after < before:
                    raise ValueError("Motion controls SDK timestamp regressed during read")
                axes = []
                for name, value in (("right_axis", right_axis), ("left_axis", left_axis)):
                    raw = np.asarray(value)
                    if raw.shape != (2,):
                        raise ValueError(f"{name} must contain exactly two axes")
                    if any(isinstance(component, (bool, np.bool_))
                           or not isinstance(component, (int, float, np.integer, np.floating))
                           or not np.isfinite(component) or not -1 <= component <= 1
                           for component in value):
                        raise ValueError(f"{name} must contain finite numbers in [-1,1]")
                    axes.append([float(component) for component in value])
                if not isinstance(left_y, (bool, np.bool_, int, np.integer)) or left_y not in (0, 1):
                    raise ValueError("Motion controls left Y must be a boolean or integer 0/1")
                if before != after:
                    if attempt == 3:
                        raise ValueError("SDK timestamp changed during motion controls read")
                    previous_after = after
                    continue
                result.update(valid=True, right_axis=axes[0], left_axis=axes[1], left_y=bool(left_y))
                break
        except Exception as exc:
            result["error"] = f"{type(exc).__name__}: {exc}"
        finally:
            received = time.monotonic_ns()
            result["pc_read_ns"] = result["stream_pc_read_ns"] = received
        return result

    def close(self) -> None:
        if self.connected:
            self.connected = False
            self._sdk.close()


class RealManBackend:
    """Six-axis manufacturer IK with controller feedback and explicit writes."""

    def __init__(self, robot_config: dict, motion_enabled: bool = False, *, sdk: Any = None,
                 stop_confirmation_timeout_s: float = 1.0):
        if (isinstance(stop_confirmation_timeout_s, bool)
                or not isinstance(stop_confirmation_timeout_s, (int, float))
                or not np.isfinite(stop_confirmation_timeout_s)
                or not .12 < stop_confirmation_timeout_s <= MAX_STOP_CONFIRMATION_TIMEOUT_S):
            raise ValueError("stop_confirmation_timeout_s must be >0.12 and <=2.5 seconds")
        self.stop_confirmation_timeout_s = float(stop_confirmation_timeout_s)
        self.config = dict(robot_config)
        if self.config.get("model", "RML63III-6FB") != "RML63III-6FB":
            raise ValueError("Only the verified RML63III-6FB manufacturer algorithm is supported")
        if self.config.get("stop_mode", "slow") not in ("slow", "quick"):
            raise ValueError("stop_mode must be slow or quick")
        hold_on_stop = self.config.get("stop_hold_current_joint", False)
        if type(hold_on_stop) is not bool:
            raise ValueError("stop_hold_current_joint must be a boolean")
        if hold_on_stop:
            raise ValueError("stop_hold_current_joint=true is retired: stopping must not send a new CANFD target")
        self.motion_enabled = bool(motion_enabled)
        self._sdk = sdk
        self.arm = None
        self.algorithm = None
        self.connected = False
        self.lower_deg = np.empty(0)
        self.upper_deg = np.empty(0)
        self.metadata: dict = {}
        self._gripper: dict = {}
        self._gripper_sample_ns = 0
        self._gripper_refresh_interval_ns = 50_000_000
        self._gripper_commanded = False
        self._execution_status_cache: dict = {}
        self.last_stop_report: dict | None = None
        self._joint_command_attempted = False
        self._arm_stop_latched = False
        capture_status = self.config.get("capture_controller_motion_status", False)
        if type(capture_status) is not bool:
            raise ValueError("capture_controller_motion_status must be a boolean")
        self.capture_controller_motion_status = capture_status
        self._motion_status_lock = threading.Lock()
        self._motion_status_latest: dict | None = None
        self._motion_status_events = deque(maxlen=1024)
        self._motion_status_ready = threading.Event()
        self._motion_status_callback = None
        self._motion_status_original_push: dict | None = None
        self._motion_status_push_may_be_modified = False
        self._motion_status_capture_metadata = {"enabled": False}

    def connect(self) -> dict:
        if self.connected:
            raise RuntimeError("Robot is already connected")
        self._joint_command_attempted = False
        self._arm_stop_latched = False
        self.last_stop_report = None
        with self._motion_status_lock:
            self._motion_status_latest = None
            self._motion_status_events.clear()
        self._motion_status_ready.clear()
        self._motion_status_callback = None
        self._motion_status_original_push = None
        self._motion_status_push_may_be_modified = False
        self._motion_status_capture_metadata = {"enabled": False}
        self.metadata = {}
        if self._sdk is None:
            self._sdk = importlib.import_module("Robotic_Arm.rm_robot_interface")
        sdk = self._sdk
        try:
            self.arm = sdk.RoboticArm(sdk.rm_thread_mode_e.RM_TRIPLE_MODE_E)
            handle = self.arm.rm_create_robot_arm(self.config.get("ip", "192.0.2.1"), int(self.config.get("port", 8080)))
            if handle is None or getattr(handle, "id", -1) < 0:
                raise ConnectionError("Could not connect to RealMan controller")
            self.connected = True
            if getattr(self.arm, "arm_dof", None) != 6:
                raise RuntimeError("Controller must report exactly six joints")
            info = _read_result(self.arm.rm_get_arm_software_info(), "rm_get_arm_software_info")
            if not isinstance(info, dict) or info.get("product_version") != self.config.get("model", "RML63III-6FB"):
                raise RuntimeError(f"Controller model does not match configured algorithm: {info!r}")
            if self.capture_controller_motion_status:
                self._enable_controller_motion_status_capture()
            work = _read_result(self.arm.rm_get_current_work_frame(), "rm_get_current_work_frame")
            tool = _read_result(self.arm.rm_get_current_tool_frame(), "rm_get_current_tool_frame")
            dh = _read_result(self.arm.rm_get_DH_data(), "rm_get_DH_data")
            if not isinstance(dh, dict):
                raise RuntimeError("Malformed controller DH parameters")
            dh = {key: _vector(dh.get(key), 6, f"DH {key}").tolist()
                  for key in ("d", "a", "alpha", "offset")}
            self.lower_deg = _vector(_read_result(self.arm.rm_get_joint_min_pos(), "rm_get_joint_min_pos"), 6, "joint lower limits")
            self.upper_deg = _vector(_read_result(self.arm.rm_get_joint_max_pos(), "rm_get_joint_max_pos"), 6, "joint upper limits")
            if np.any(self.lower_deg >= self.upper_deg):
                raise RuntimeError("Controller joint limits are invalid")
            status = self._execution_status()
            if self.motion_enabled and (status["run_mode"] != 1 or status["joint_enable"] != [1] * 6):
                raise RuntimeError("Real mode and six enabled joints are required before motion")
            # The controller's actual geometry differs from the SDK nominal
            # RML63III model on this machine. Set LOCAL algorithm data only.
            self.algorithm = sdk.Algo(sdk.rm_robot_arm_model_e.RM_MODEL_RM_63_III_E,
                                      sdk.rm_force_type_e.RM_MODEL_RM_ISF_E,
                                      arm_dof=6, dh=sdk.rm_dh_t(**dh))
            self.algorithm.rm_algo_set_workframe(self._make_frame(work))
            self.algorithm.rm_algo_set_toolframe(self._make_frame(tool))
            self.algorithm.rm_algo_set_joint_min_limit(self.lower_deg.tolist())
            self.algorithm.rm_algo_set_joint_max_limit(self.upper_deg.tolist())
            self.algorithm.rm_algo_set_redundant_parameter_traversal_mode(False)
            measured = self.read()
            predicted = self.fk(measured.joint_deg)
            position_error = float(np.linalg.norm(predicted.position - measured.pose.position))
            orientation_error = float(np.rad2deg(angle_between(predicted.quaternion, measured.pose.quaternion)))
            fk_matches = position_error <= .002 and orientation_error <= .5
            self.metadata = {
                "info": info, "active_work_frame": work, "active_tool_frame": tool,
                "execution_status": status,
                "limits_deg": {"lower": self.lower_deg.tolist(), "upper": self.upper_deg.tolist()},
                "algorithm_model": "RM_MODEL_UNIVERSAL_E", "algorithm_force_type": "RM_MODEL_RM_ISF_E",
                "algorithm_parameter_source": "controller_DH", "controller_dh": dh,
                "fk_check": {"position_error_m": position_error, "orientation_error_deg": orientation_error, "passed": fk_matches},
                "motion_enabled": self.motion_enabled,
                "stop_mode": self.config.get("stop_mode", "slow"),
                "stop_hold_current_joint": self.config.get("stop_hold_current_joint", False),
                "xr_tracking_validity_available": False,
                "controller_motion_status_capture": dict(self._motion_status_capture_metadata),
            }
            if self.motion_enabled and not fk_matches:
                raise RuntimeError(f"Offline FK disagrees with controller pose; verify tool/work frames and model: {self.metadata['fk_check']}")
            return self.metadata
        except BaseException:
            self.close()
            raise

    def _make_frame(self, data: Any):
        if not isinstance(data, dict) or not isinstance(data.get("name"), str):
            raise RuntimeError(f"Malformed active frame: {data!r}")
        pose = _vector(data.get("pose"), 6, "active frame pose")
        values = _vector([data.get(key, 0) for key in ("payload", "x", "y", "z")], 4, "frame payload")
        return self._sdk.rm_frame_t(frame_name=data["name"], pose=pose.tolist(), payload=float(values[0]), x=float(values[1]), y=float(values[2]), z=float(values[3]))

    def _local_route_ip(self) -> str:
        """Find the local address used to reach the controller without sending data."""
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.connect((self.config.get("ip", "192.0.2.1"), int(self.config.get("port", 8080))))
            return str(sock.getsockname()[0])
        finally:
            sock.close()

    def _on_realtime_arm_state(self, state) -> None:
        """Tiny ctypes callback: copy only status and host receipt time."""
        received_ns = time.monotonic_ns()
        try:
            error_code = int(state.errCode)
            status_code = int(state.arm_current_status)
            try:
                status_name = self._sdk.rm_udp_arm_current_status_e(status_code).name
            except (AttributeError, TypeError, ValueError):
                status_name = "UNKNOWN"
            sample = {"arm_current_status": status_code,
                      "arm_current_status_name": status_name,
                      "errCode": error_code,
                      "pc_received_monotonic_ns": received_ns}
        except Exception as exc:
            sample = {"callback_error": f"{type(exc).__name__}: {exc}",
                      "pc_received_monotonic_ns": received_ns}
        with self._motion_status_lock:
            previous = self._motion_status_latest
            self._motion_status_latest = sample
            self._motion_status_ready.set()
            if ("arm_current_status" in sample
                    and (previous is None
                         or previous.get("arm_current_status") != sample["arm_current_status"])):
                self._motion_status_events.append({
                    "event": "controller_motion_status",
                    "arm_current_status": sample["arm_current_status"],
                    "arm_current_status_name": sample["arm_current_status_name"],
                    "errCode": sample["errCode"],
                    "pc_monotonic_ns": received_ns,
                    "timestamp_source": "host monotonic time at RealMan UDP callback receipt",
                })

    def _build_realtime_push_config(self, values: dict, custom_values: dict):
        custom = self._sdk.rm_udp_custom_config_t(
            joint_speed=int(custom_values["joint_speed"]),
            lift_state=int(custom_values["lift_state"]),
            expand_state=int(custom_values["expand_state"]),
            hand_state=int(custom_values["hand_state"]),
            arm_current_status=int(custom_values["arm_current_status"]),
            aloha_state=int(custom_values["aloha_state"]),
            plus_base=int(custom_values["plus_base"]),
            plus_state=int(custom_values["plus_state"]),
        )
        return self._sdk.rm_realtime_push_config_t(
            cycle=int(values["cycle"]), enable=bool(values["enable"]),
            port=int(values["port"]), force_coordinate=int(values["force_coordinate"]),
            ip=str(values["ip"]), custom_config=custom,
        )

    def _enable_controller_motion_status_capture(self) -> None:
        result = self.arm.rm_get_realtime_push()
        if not isinstance(result, (tuple, list)) or len(result) != 2 or result[0] != 0:
            raise RuntimeError(f"rm_get_realtime_push failed: {result!r}")
        original = result[1]
        if not isinstance(original, dict) or not isinstance(original.get("custom_config"), dict):
            raise RuntimeError("Malformed RealMan realtime push configuration")
        if not original.get("enable"):
            raise RuntimeError("Controller UDP state push is disabled; refusing to enable a global push target")
        local_ip = self._local_route_ip()
        if original.get("ip") != local_ip:
            raise RuntimeError(
                "Controller UDP state push targets a different IP; refusing to redirect its global stream "
                f"({original.get('ip')!r} != local route {local_ip!r})"
            )
        port = original.get("port")
        if isinstance(port, bool) or not isinstance(port, int) or not 1 <= port <= 65535:
            raise RuntimeError(f"Invalid controller UDP push port: {port!r}")
        custom_values = original["custom_config"]
        required_custom_fields = ("joint_speed", "lift_state", "expand_state", "hand_state",
                                  "arm_current_status", "aloha_state", "plus_base", "plus_state")
        if any(key not in custom_values for key in required_custom_fields):
            raise RuntimeError("Incomplete controller UDP custom-push configuration")

        self._motion_status_original_push = dict(original,
            custom_config=dict(custom_values))
        self._motion_status_callback = self._sdk.rm_realtime_arm_state_callback_ptr(
            self._on_realtime_arm_state)
        self.arm.rm_realtime_arm_state_call_back(self._motion_status_callback)

        changed = int(custom_values["arm_current_status"]) != 1
        if changed:
            # -1 preserves all other custom reporting flags. The endpoint,
            # period, enable state, and force frame stay exactly as read.
            custom = self._sdk.rm_udp_custom_config_t(
                joint_speed=-1, lift_state=-1, expand_state=-1, hand_state=-1,
                arm_current_status=1, aloha_state=-1, plus_base=-1, plus_state=-1,
            )
            push = self._sdk.rm_realtime_push_config_t(
                cycle=int(original["cycle"]), enable=bool(original["enable"]),
                port=int(original["port"]), force_coordinate=int(original["force_coordinate"]),
                ip=str(original["ip"]), custom_config=custom,
            )
            # If the API reports an error after applying the setting, close()
            # still attempts to restore the exact original configuration.
            self._motion_status_push_may_be_modified = True
            code = self.arm.rm_set_realtime_push(push)
            if code != 0:
                raise RuntimeError(f"Temporary arm_current_status push enable failed: {code}")

        self._motion_status_capture_metadata = {
            "enabled": True,
            "source": "RealMan UDP arm_current_status",
            "local_ip": local_ip,
            "port": port,
            "cycle_field": original["cycle"],
            "original_custom_config": dict(custom_values),
            "temporarily_enabled": changed,
            "restore_on_close": changed,
            "controller_sample_timestamp_available": False,
        }
        if not self._motion_status_ready.wait(timeout=1.0):
            raise RuntimeError("No RealMan UDP arm state arrived after enabling status capture")
        initial = self._controller_motion_status_snapshot()
        if initial is None or "arm_current_status" not in initial:
            raise RuntimeError(f"Malformed RealMan UDP arm state: {initial!r}")

    def drain_controller_motion_status_events(self) -> list[dict]:
        with self._motion_status_lock:
            events = list(self._motion_status_events)
            self._motion_status_events.clear()
        return events

    def _controller_motion_status_snapshot(self) -> dict | None:
        with self._motion_status_lock:
            latest = None if self._motion_status_latest is None else dict(self._motion_status_latest)
        if latest is None:
            return None
        now_ns = time.monotonic_ns()
        latest["age_ms"] = max(0.0, (now_ns - latest["pc_received_monotonic_ns"]) / 1e6)
        latest["fresh"] = latest["age_ms"] <= 100.0
        return latest

    def _execution_status(self) -> dict:
        status = {key: _read_result(getattr(self.arm, name)(), name) for key, name in (
            ("run_mode", "rm_get_arm_run_mode"), ("joint_enable", "rm_get_joint_en_state"))}
        if status["run_mode"] not in (0, 1):
            raise RuntimeError("Invalid controller run mode")
        enables = np.asarray(status["joint_enable"]).reshape(-1)
        if enables.size != 6 or any(value not in (0, 1) for value in enables):
            raise RuntimeError("Malformed joint-enable state")
        status["joint_enable"] = enables.tolist()
        status["sampled_at_monotonic_ns"] = time.monotonic_ns()
        self._execution_status_cache = status.copy()
        return status

    def read(self) -> RobotSnapshot:
        self._require_connected()
        started = time.monotonic_ns()
        # Host query timing is an estimate for joint/TCP recording alignment;
        # the SDK does not expose the controller's actual state-sample time.
        joint_started = time.monotonic_ns()
        raw_result = self.arm.rm_get_current_arm_state()
        joint_finished = time.monotonic_ns()
        raw = _read_result(raw_result, "rm_get_current_arm_state")
        if not isinstance(raw, dict):
            raise RuntimeError("Malformed controller arm state")
        joints = _vector(raw.get("joint"), 6, "controller joints")
        err = raw.get("err")
        if not isinstance(err, dict) or type(err.get("err_len")) is not int or not isinstance(err.get("err"), list):
            raise RuntimeError(f"Malformed controller error state: {err!r}")
        if err["err_len"] != len(err["err"]) or not 0 <= err["err_len"] <= 24:
            raise RuntimeError(f"Malformed controller error state: {err!r}")
        clear = True
        for code in err["err"]:
            if isinstance(code, bool) or not isinstance(code, (int, str)):
                clear = False
                break
            try:
                clear &= int(code) == 0
            except (ValueError, OverflowError):
                clear = False
        if not clear:
            raise RuntimeError(f"Controller reports active errors: {err!r}")
        pose = pose_from_controller(raw.get("pose"))
        status = self._execution_status_cache
        status_refreshed = False
        if not status or time.monotonic_ns() - status["sampled_at_monotonic_ns"] >= 100_000_000:
            status = self._execution_status()
            status_refreshed = True
        status = status.copy()
        if self.capture_controller_motion_status:
            status["controller_motion"] = self._controller_motion_status_snapshot()
        if self.motion_enabled and (status["run_mode"] != 1 or status["joint_enable"] != [1] * 6):
            raise RuntimeError("Controller left real mode or one of the six joints became disabled")
        if self.motion_enabled and self.algorithm is not None:
            predicted = self.fk(joints)
            if (np.linalg.norm(predicted.position - pose.position) > .002
                    or np.rad2deg(angle_between(predicted.quaternion, pose.quaternion)) > .5):
                raise RuntimeError("FK disagrees with controller feedback; work/tool frames or model may have changed")
        if (not self._gripper_sample_ns
                or started - self._gripper_sample_ns >= self._gripper_refresh_interval_ns):
            first_gripper_read = not self._gripper_sample_ns
            gripper_started_ns = time.monotonic_ns()
            gripper = _read_result(self.arm.rm_get_gripper_state(), "rm_get_gripper_state")
            if not isinstance(gripper, dict) or gripper.get("error") != 0:
                raise RuntimeError(f"Invalid/error gripper state: {gripper!r}")
            self._gripper_sample_ns = time.monotonic_ns()
            # Offset the first refresh, and re-stagger after a delayed read
            # makes both caches expire together. Never lengthen the existing
            # 100 ms refresh interval or move SDK calls to another thread.
            self._gripper_refresh_interval_ns = (50_000_000 if
                first_gripper_read or status_refreshed else 100_000_000)
            self._gripper = dict(gripper, opening=opening_from_feedback(gripper),
                                 closed_zero_offset=closed_zero_offset(gripper),
                                 sampled_at_monotonic_ns=self._gripper_sample_ns,
                                 query_started_ns=gripper_started_ns,
                                 query_finished_ns=self._gripper_sample_ns,
                                 sample_timestamp_ns=(gripper_started_ns + self._gripper_sample_ns) // 2)
        return RobotSnapshot(joints, pose, self._gripper.copy(), started, time.monotonic_ns(),
                             status.copy(), joint_started, joint_finished)

    def _require_connected(self) -> None:
        if not self.connected:
            raise RuntimeError("Robot backend is not connected")

    def _require_motion(self) -> None:
        self._require_connected()
        if not self.motion_enabled:
            raise PermissionError("Actuator commands are disabled in dry-run mode")

    def solve_ik(self, pose: Pose, seed_deg: np.ndarray) -> np.ndarray | None:
        self._require_connected()
        pose = pose.normalized()
        seed = _vector(seed_deg, 6, "IK seed")
        # SDK structure reserves seven slots; only the six arm joints are used.
        params = self._sdk.rm_inverse_kinematics_params_t(q_in=seed.tolist() + [0.0], q_pose=np.r_[pose.position, pose.quaternion].tolist(), flag=0)
        result = self.algorithm.rm_algo_inverse_kinematics(params)
        if not isinstance(result, (tuple, list)) or len(result) != 2:
            raise RuntimeError("Malformed manufacturer IK result")
        code, values = result
        if code == 1:
            return None
        if code != 0:
            raise RuntimeError(f"Manufacturer IK parameter/algorithm error: {code}")
        solution = _vector(values, 6, "IK output")
        predicted = self.fk(solution)
        if (np.linalg.norm(predicted.position - pose.position) > .0002
                or np.rad2deg(angle_between(predicted.quaternion, pose.quaternion)) > .05):
            raise RuntimeError("Manufacturer IK returned a solution with excessive FK residual")
        return solution

    def fk(self, joint_deg: np.ndarray) -> Pose:
        self._require_connected()
        joints = _vector(joint_deg, 6, "FK joints")
        return pose_from_controller(self.algorithm.rm_algo_forward_kinematics(joints.tolist(), flag=0))

    def send_joint(self, joint_deg: np.ndarray) -> None:
        self._require_motion()
        if self._arm_stop_latched:
            raise PermissionError("Arm targets are blocked after stop until verified release/re-engagement")
        joints = _vector(joint_deg, 6, "joint command")
        if np.any(joints < self.lower_deg) or np.any(joints > self.upper_deg):
            raise ValueError("Joint command outside controller limits")
        # A nonzero/exceptional result does not prove the target never reached
        # the controller; runtime must still stop and verify feedback.
        self._joint_command_attempted = True
        code = self.arm.rm_movej_canfd(joints.tolist(), follow=False, expand=0, trajectory_mode=0, radio=0)
        if code != 0:
            raise RuntimeError(f"rm_movej_canfd failed: SDK return code {code}")

    def trajectory_idle(self) -> bool:
        self._require_connected()
        result = self.arm.rm_get_arm_current_trajectory()
        if (not isinstance(result, dict) or result.get('return_code') != 0
                or type(result.get('trajectory_type')) is not int
                or result['trajectory_type'] not in (0, 1, 2, 3, 4)):
            raise RuntimeError(f'rm_get_arm_current_trajectory failed: {result!r}')
        return result['trajectory_type'] == 0

    def move_initial_joints(self, joint_deg, *, speed_percent=5, margin_deg=10):
        """Submit one unblended MoveJ; the caller polls arrival and can stop it."""
        self._require_motion()
        if self._arm_stop_latched:
            raise PermissionError('Initial MoveJ blocked by the arm stop latch')
        joints = _vector(joint_deg, 6, 'initial joint target')
        if type(speed_percent) is not int or not 1 <= speed_percent <= 10:
            raise ValueError('Initial MoveJ speed_percent must be 1..10')
        if (isinstance(margin_deg, bool) or not np.isfinite(margin_deg) or margin_deg < 10
                or np.any(joints < self.lower_deg+margin_deg)
                or np.any(joints > self.upper_deg-margin_deg)):
            raise ValueError('Initial joint target outside limits with the required margin')
        if not self.trajectory_idle():
            raise RuntimeError('初始化拒绝：控制器还有正在规划的轨迹')
        self._joint_command_attempted = True
        code = self.arm.rm_movej(joints.tolist(), v=speed_percent, r=0, connect=0, block=0)
        if code != 0:
            raise RuntimeError(f'rm_movej failed: SDK return code {code}')

    def send_pose(self, pose: Pose) -> None:
        self._require_motion()
        if self._arm_stop_latched:
            raise PermissionError("Arm targets are blocked after stop until verified release/re-engagement")
        pose = pose.normalized()
        code = self.arm.rm_movep_canfd(np.r_[pose.position, pose.quaternion].tolist(), follow=False, trajectory_mode=0, radio=0)
        if code != 0:
            raise RuntimeError(f"rm_movep_canfd failed: SDK return code {code}")

    def set_gripper(self, position: int) -> None:
        self._require_motion()
        if type(position) is not int or not 1 <= position <= 1000:
            raise ValueError("Gripper position must be an integer in [1,1000]")
        if self._gripper.get("enable_state") != 1 or self._gripper.get("status") != 1:
            raise RuntimeError("夹爪当前未使能或离线；先核对连接和配置")
        self._gripper_commanded = True
        code = self.arm.rm_set_gripper_position(position, block=False, timeout=0)
        if code != 0:
            raise RuntimeError(f"rm_set_gripper_position failed: SDK return code {code}")

    def stop(self) -> dict:
        """Latch arm writes, request stop, and leave feedback confirmation to runtime.

        An ACK establishes only receipt. No CANFD target is sent during stop or
        cleanup, including when a previous joint target had an uncertain result.
        """
        self._require_motion()
        self._arm_stop_latched = True
        quick = self.config.get("stop_mode", "slow") == "quick"
        hold_on_stop = self.config.get("stop_hold_current_joint", False)
        report = dict(type="stop_without_target", stop_mode="quick" if quick else "slow",
                      stop_started_ns=time.monotonic_ns(), stop_sdk_returned_ns=None,
                      stop_sdk_return_code=None, hold_attempted=False,
                      hold_succeeded=False, error=None)
        self.last_stop_report = report
        try:
            # Even a mutated legacy flag must not prevent the stop itself or
            # reintroduce a CANFD write. Construction/config validation reject it.
            if type(hold_on_stop) is not bool or hold_on_stop:
                report['retired_hold_flag_ignored'] = True
            code = self.arm.rm_set_arm_stop() if quick else self.arm.rm_set_arm_slow_stop()
            report["stop_sdk_return_code"] = code
            if code != 0:
                raise RuntimeError(f"{'Quick' if quick else 'Slow'} stop failed: SDK return code {code}")
            report["stop_sdk_returned_ns"] = time.monotonic_ns()
            return report
        except Exception as exc:
            report["error"] = f"{type(exc).__name__}: {exc}"
            failure = RuntimeError(f"Arm stop failed: {exc}")
            failure.stop_report = report
            raise failure from exc

    def resume_arm_motion(self, confirmation: dict) -> None:
        """Clear only the local write latch after runtime's real-release gate.

        This sends no command and does not restore a trajectory. An old stop
        confirmation cannot authorize a new connection or a later stop.
        """
        self._require_motion()
        report = self.last_stop_report or {}
        ack = report.get('stop_sdk_returned_ns')
        if not self._arm_stop_latched or not isinstance(confirmation, dict) or ack is None:
            raise PermissionError('A successful stop and confirmed feedback are required to rearm')
        try:
            def validate_evidence(proof):
                if not isinstance(proof, dict) or proof.get('event') != 'stop_confirmed':
                    raise ValueError('Not a stop confirmation')
                requested = proof['requested_monotonic_ns']
                sample = proof['confirmed_sample_timestamp_ns']
                confirmed = proof['pc_monotonic_ns']
                deadline = proof['deadline_monotonic_ns']
                if (any(type(x) is not int for x in (requested, sample, confirmed, deadline))
                        or not 0 <= requested <= sample <= confirmed <= deadline
                        or sample < ack
                        or not 0 < deadline-requested <= round(self.stop_confirmation_timeout_s*1e9)
                        or type(proof.get('window_sample_count')) is not int
                        or proof['window_sample_count'] < 3):
                    raise ValueError('Invalid stop confirmation times/count')
                for key, minimum, maximum in (
                        ('window_duration_ms', 120., self.stop_confirmation_timeout_s*1000),
                        ('stable_range_limit_deg', 0., .02),
                        ('max_joint_range_deg', 0., .02)):
                    value = proof[key]
                    if (isinstance(value, bool) or not isinstance(value, (int,float))
                            or not np.isfinite(value) or not minimum <= value <= maximum):
                        raise ValueError('Invalid stability evidence')
                window_start = sample-round(proof['window_duration_ms']*1e6)
                if window_start < max(ack, requested):
                    raise ValueError('Stability window predates stop ACK or observation request')
                raw_ranges = np.asarray(proof['joint_range_deg'])
                if raw_ranges.dtype.kind not in 'iuf':
                    raise ValueError('Invalid per-joint stability ranges')
                ranges = _vector(raw_ranges, 6, 'stability ranges')
                if (np.any(ranges < 0) or np.max(ranges) > proof['stable_range_limit_deg']+1e-12
                        or abs(float(np.max(ranges))-proof['max_joint_range_deg']) > 1e-9):
                    raise ValueError('Per-joint stability does not match summary')
                return requested, confirmed

            # A fresh read-only rearm window must remain linked to the first
            # successful stop. It cannot turn a timed-out first stop into success.
            initial = confirmation.get('initial_stop_confirmation', confirmation)
            original_requested, _ = validate_evidence(initial)
            if not original_requested <= report['stop_started_ns'] <= ack:
                raise ValueError('Initial confirmation does not belong to this stop')
            if (initial is not confirmation
                    and confirmation.get('original_stop_requested_ns') != original_requested):
                raise ValueError('Rearm proof lost original stop identity')
            validate_evidence(confirmation)
            # Validate every static condition before classifying an expired
            # proof as recoverable. Check freshness at the actual point of
            # rearming, after validation, so no old proof clears the write lock.
            now = time.monotonic_ns()
            sample = confirmation['confirmed_sample_timestamp_ns']
            if now < confirmation['pc_monotonic_ns']:
                raise ValueError('Stop confirmation is in the future')
        except (KeyError, TypeError, ValueError) as exc:
            raise PermissionError('A valid post-stop stability confirmation is required to rearm') from exc
        if now - sample > 80_000_000:
            raise RearmEvidenceExpired(sample_timestamp_ns=sample, checked_at_ns=now)
        self._arm_stop_latched = False

    def stop_all(self) -> dict | None:
        """Stop the arm and request feedback-position hold for a commanded gripper.

        The SDK has no independent gripper pause API. Physical hold performance
        must be checked on the real gripper; errors must not be reported as stop.
        """
        self._require_motion()
        errors = []
        stop_report = None
        try:
            stop_report = self.stop()
        except Exception as exc:
            errors.append(str(exc))
        if self._gripper_commanded:
            try:
                state = _read_result(self.arm.rm_get_gripper_state(), "rm_get_gripper_state")
                if not isinstance(state, dict) or state.get("error") != 0 or state.get("status") != 1 or state.get("enable_state") != 1:
                    raise RuntimeError("夹爪保持失败：当前状态不可用")
                position = opening_from_feedback(state)
                if position is None:
                    raise RuntimeError("夹爪保持失败：无效位置反馈")
                hold = min(MAX_OPENING, max(CLOSED_OPENING, int(round(position))))
                code = self.arm.rm_set_gripper_position(hold, block=False, timeout=0)
                if code != 0:
                    raise RuntimeError(f"Gripper feedback-position hold failed: SDK return code {code}")
            except Exception as exc:
                errors.append(str(exc))
        if errors:
            failure = RuntimeError("; ".join(errors))
            if self.last_stop_report is not None:
                failure.stop_report = self.last_stop_report
            raise failure
        return stop_report

    def close(self) -> None:
        connected, self.connected = self.connected, False
        self.algorithm = None
        errors = []
        if connected and self.arm is not None:
            if self._motion_status_push_may_be_modified and self._motion_status_original_push is not None:
                try:
                    original = self._motion_status_original_push
                    config = self._build_realtime_push_config(original, original["custom_config"])
                    code = self.arm.rm_set_realtime_push(config)
                    self._motion_status_capture_metadata["restore_return_code"] = code
                    if code != 0:
                        errors.append(f"realtime push restore failed: SDK return code {code}")
                except Exception as exc:
                    self._motion_status_capture_metadata["restore_error"] = f"{type(exc).__name__}: {exc}"
                    errors.append(f"realtime push restore failed: {exc}")
                finally:
                    self._motion_status_push_may_be_modified = False
                self.metadata["controller_motion_status_capture"] = dict(
                    self._motion_status_capture_metadata)
            try:
                result = self.arm.rm_delete_robot_arm()
                if result != 0:
                    errors.append(f"rm_delete_robot_arm failed: SDK return code {result}")
            except Exception as exc:
                errors.append(f"rm_delete_robot_arm failed: {exc}")
            try:
                # The RealMan SDK exposes this callback as a process-global
                # registration and has no unregister API. Keep the CFUNCTYPE
                # object alive until rm_destroy() has stopped SDK threads.
                result = self.arm.rm_destroy()
                self._motion_status_capture_metadata["sdk_destroy_return_code"] = result
                if result != 0:
                    errors.append(f"rm_destroy failed: SDK return code {result}")
            except Exception as exc:
                self._motion_status_capture_metadata["sdk_destroy_error"] = (
                    f"{type(exc).__name__}: {exc}")
                errors.append(f"rm_destroy failed: {exc}")
            finally:
                self._motion_status_callback = None
                self.metadata["controller_motion_status_capture"] = dict(
                    self._motion_status_capture_metadata)
        if errors:
            raise RuntimeError("; ".join(errors))
