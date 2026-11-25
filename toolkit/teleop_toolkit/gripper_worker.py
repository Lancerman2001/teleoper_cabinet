"""Blocking gripper SDK calls isolated from the arm/XR control process.

Cancellation invalidates unclaimed moves. A move already claimed by the worker
is in flight and cannot be interrupted inside the SDK. close() waits for that
call, any requested feedback hold, and disconnect (or explicitly terminates on
timeout) before the caller may use a main-process fallback hold.
"""
from __future__ import annotations

import importlib
from contextlib import contextmanager
import math
import multiprocessing as mp
import queue
import signal
import time

from .gripper_opening import CLOSED_OPENING, MAX_OPENING, closed_zero_offset, opening_from_feedback


def _checked(result, name):
    if not isinstance(result, (tuple, list)) or len(result) != 2 or result[0] != 0:
        raise RuntimeError(f"{name} failed: {result!r}")
    return result[1]


def _usable_state(state):
    if not isinstance(state, dict) or state.get("enable_state") != 1 or state.get("status") != 1 or state.get("error") != 0:
        message = f"Gripper is not enabled/online/error-free: {state!r}"
        if (isinstance(state, dict)
                and all(type(state.get(key)) is int and state[key] == 0
                        for key in _COLD_STATE_FIELDS)):
            message += ("；夹爪返回全零状态，尚未确认初始化/在线。"
                        "先运行 ./gripper_ab.sh --enable-motion，输入 OK，按提示用 A 恢复供电/初始化；"
                        "显示“夹爪已就绪”后 Ctrl+C，再运行 ./full_test.sh。")
        raise RuntimeError(message)
    return state


_COLD_STATE_FIELDS = ("enable_state", "status", "error", "mode", "current_force", "temperature", "actpos")


def _cold_state_kind(state):
    """Only a complete native all-zero cache can be uninitialized, not faulty."""
    if (not isinstance(state, dict)
            or any(type(state.get(key)) is not int for key in _COLD_STATE_FIELDS)):
        raise RuntimeError(f"Malformed cold-start gripper state: {state!r}")
    if all(state[key] == 0 for key in _COLD_STATE_FIELDS):
        return "UNKNOWN"
    _usable_state(state)
    return "READY"


def _cold_status(status):
    if not isinstance(status, dict):
        raise RuntimeError("Malformed gripper bootstrap status")
    voltage = status.get("tool_voltage_type")
    if type(voltage) is not int or voltage not in (0, 2):
        raise RuntimeError(f"Cold-start requires tool voltage 0V or 12V: {voltage!r}")
    kind = _cold_state_kind(status.get("state"))
    phase = "POWER_OFF" if voltage == 0 else ("READY" if kind == "READY" else "WAIT_INIT_A")
    return dict(status, bootstrap_phase=phase)


class _SDKDriver:
    """A raw peripheral-only SDK connection; never constructs Algo."""

    def __init__(self, config):
        self.config = config
        self.cold_start = config.get("gripper_cold_start", False)
        if type(self.cold_start) is not bool:
            raise ValueError("gripper_cold_start must be a boolean")
        self.arm = None
        self.connected = False

    def connect(self):
        sdk = importlib.import_module("Robotic_Arm.rm_robot_interface")
        self.arm = sdk.RoboticArm(sdk.rm_thread_mode_e.RM_TRIPLE_MODE_E)
        handle = self.arm.rm_create_robot_arm(self.config["ip"], int(self.config.get("port", 8080)))
        if handle is None or getattr(handle, "id", -1) < 0:
            raise RuntimeError("Could not connect gripper worker to controller")
        self.connected = True
        info = _checked(self.arm.rm_get_arm_software_info(), "rm_get_arm_software_info")
        expected = self.config.get("model", "RML63III-6FB")
        if not isinstance(info, dict) or info.get("product_version") != expected:
            raise RuntimeError(f"Worker controller model does not match {expected!r}")
        if self.cold_start:
            return dict(self.read_bootstrap_status(), info=info)
        return {"info": info, "state": self.read_state()}

    def read_state(self):
        state = _checked(self.arm.rm_get_gripper_state(), "rm_get_gripper_state")
        if self.cold_start:
            _cold_state_kind(state)
        else:
            _usable_state(state)
        return dict(state, opening=opening_from_feedback(state), closed_zero_offset=closed_zero_offset(state),
                    sampled_at_monotonic_ns=time.monotonic_ns())

    def read_bootstrap_status(self):
        if not self.cold_start:
            raise PermissionError("Cold-start bootstrap is disabled")
        protocol = self.arm.rm_get_tool_rs485_mode()
        if (not isinstance(protocol, dict) or type(protocol.get("return_code")) is not int
                or protocol["return_code"] != 0 or type(protocol.get("mode")) is not int
                or protocol["mode"] != 0 or type(protocol.get("baudrate")) is not int
                or protocol["baudrate"] != 115200):
            raise RuntimeError(f"Cold-start requires default tool RS485 mode at 115200: {protocol!r}")
        plus = _checked(self.arm.rm_get_rm_plus_mode(), "rm_get_rm_plus_mode")
        if type(plus) is not int or plus != 0:
            raise RuntimeError(f"Cold-start requires RM_ARM+ disabled: {plus!r}")
        voltage = _checked(self.arm.rm_get_tool_voltage(), "rm_get_tool_voltage")
        return _cold_status({"state": self.read_state(), "tool_voltage_type": voltage,
                             "tool_rs485_mode": protocol, "rm_plus_mode": plus})

    def set_tool_voltage(self, voltage_type):
        if not self.cold_start or type(voltage_type) is not int or voltage_type != 2:
            raise PermissionError("Only explicit cold-start restoration to 12V is allowed")
        code = self.arm.rm_set_tool_voltage(voltage_type)
        if code != 0:
            raise RuntimeError(f"rm_set_tool_voltage failed: SDK return code {code}")

    def set_position(self, position):
        code = self.arm.rm_set_gripper_position(position, block=False, timeout=0)
        if code != 0:
            raise RuntimeError(f"rm_set_gripper_position failed: SDK return code {code}")

    def close(self):
        if self.connected:
            self.connected = False
            code = self.arm.rm_delete_robot_arm()
            if code != 0:
                raise RuntimeError(f"Worker disconnect failed: SDK return code {code}")


def _worker_main(config, commands, results, epoch, hold_id, closing, driver_factory):
    # PTY Ctrl-C belongs to the parent; finish an in-flight SDK call and the
    # parent's requested hold instead of raising KeyboardInterrupt in this child.
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    driver = None
    commanded = False
    faulted = False
    active = None
    hold_attempted = False
    cold_start = config.get("gripper_cold_start", False) is True
    # Restoring power never authorizes a jaw move. Even a stale ready cache
    # must wait for another explicit A before accepting ordinary A/B moves.
    power_init_pending = False
    observed_ready = False

    def emit(event, *, optional=False, **fields):
        row = dict(event=event, pc_monotonic_ns=time.monotonic_ns(), **fields)
        try:
            results.put(row, block=not optional, timeout=None if optional else .2)
        except queue.Full:
            if not optional:
                raise RuntimeError("Gripper result queue is full")

    def cancel(request, reason):
        emit("gripper_cancelled", request_id=request["request_id"], kind=request["kind"],
             position=request.get("position"), reason=reason)

    def claim(request):
        # Dispatch is linearized here. No lock is held during any SDK call.
        with epoch.get_lock():
            if closing.value or request["epoch"] != epoch.get_obj().value or hold_id.value:
                return False
            if time.monotonic_ns() >= request["deadline_ns"]:
                return False
            return True

    def cold_status():
        nonlocal power_init_pending, observed_ready
        status = _cold_status(driver.read_bootstrap_status())
        if observed_ready and status["bootstrap_phase"] != "READY":
            raise RuntimeError("Gripper lost its confirmed ready state or 12V supply")
        if status["tool_voltage_type"] == 0:
            power_init_pending = True
        if power_init_pending and status["tool_voltage_type"] == 2:
            status["bootstrap_phase"] = "WAIT_INIT_A"
        if status["bootstrap_phase"] == "READY":
            observed_ready = True
        return status

    def emit_state():
        if cold_start:
            status = cold_status()
            emit("gripper_state", optional=True, state=status["state"],
                 bootstrap_phase=status["bootstrap_phase"], tool_voltage_type=status["tool_voltage_type"])
        else:
            emit("gripper_state", optional=True, state=driver.read_state())

    def bootstrap(request):
        nonlocal commanded, hold_attempted, power_init_pending, observed_ready
        status = {"bootstrap_phase": "FAULT", "tool_voltage_type": None, "state": None}
        flags = dict(supply_write_attempted=False, supply_write_succeeded=False,
                     jaw_write_attempted=False, jaw_write_succeeded=False)
        error = None
        started = None
        try:
            status = cold_status()
            if not claim(request):
                cancel(request, "cancelled_or_expired")
                return
            started = time.monotonic_ns()
            emit("gripper_started", request_id=request["request_id"], kind="bootstrap", position=request["position"],
                 started_ns=started)
            if status["tool_voltage_type"] == 0:
                if not claim(request):
                    cancel(request, "cancelled_or_expired")
                    return
                flags["supply_write_attempted"] = True
                driver.set_tool_voltage(2)
                flags["supply_write_succeeded"] = True
                power_init_pending = True
                status = dict(status, bootstrap_phase="WAIT_INIT_A", tool_voltage_type=2)
            elif status["bootstrap_phase"] != "READY":
                if not claim(request):
                    cancel(request, "cancelled_or_expired")
                    return
                flags["jaw_write_attempted"] = True
                commanded = True
                hold_attempted = False
                driver.set_position(request["position"])
                flags["jaw_write_succeeded"] = True
                # The action is already in flight. Confirmation is read-only;
                # never issue a delayed second write after the request expires.
                deadline = time.monotonic() + 1.5
                while True:
                    confirmed = _cold_status(driver.read_bootstrap_status())
                    if confirmed["tool_voltage_type"] != 2:
                        raise RuntimeError("Gripper lost 12V during bootstrap confirmation")
                    state = confirmed["state"]
                    kind = _cold_state_kind(state)
                    status = dict(status, state=state, bootstrap_phase="WAIT_INIT_A")
                    emit("gripper_state", optional=True, state=state,
                         bootstrap_phase="WAIT_INIT_A", tool_voltage_type=2)
                    if time.monotonic() > deadline:
                        raise TimeoutError("Gripper bootstrap did not confirm enabled/online within 1.5s")
                    if kind == "READY":
                        power_init_pending = False
                        observed_ready = True
                        status["bootstrap_phase"] = "READY"
                        break
                    if time.monotonic() >= deadline:
                        raise TimeoutError("Gripper bootstrap did not confirm enabled/online within 1.5s")
                    time.sleep(.02)
            finished = time.monotonic_ns()
            emit("gripper_completed", request_id=request["request_id"], kind="bootstrap", position=request["position"],
                 started_ns=started, finished_ns=finished, elapsed_ms=(finished-started)/1e6,
                 sdk_return_code=0)
        except BaseException as exc:
            error = f"{type(exc).__name__}: {exc}"
            status["bootstrap_phase"] = "FAULT"
            raise
        finally:
            emit("gripper_bootstrap_result", request_id=request["request_id"], kind="bootstrap",
                 phase=status["bootstrap_phase"], bootstrap_phase=status["bootstrap_phase"],
                 tool_voltage_type=status["tool_voltage_type"], state=status["state"],
                 error=error, **flags)

    def perform_hold(request_id, reason):
        nonlocal active, commanded, hold_attempted
        active = {"request_id": request_id, "kind": "hold"}
        hold_attempted = True
        if not commanded:
            cancel(active, "no_commanded_gripper")
            return
        state = _usable_state(driver.read_state())
        value = opening_from_feedback(state)
        if value is None:
            raise RuntimeError("Invalid gripper feedback position for hold")
        position = min(MAX_OPENING, max(CLOSED_OPENING, int(round(value))))
        started = time.monotonic_ns()
        emit("gripper_started", request_id=request_id, kind="hold", position=position,
             started_ns=started, reason=reason)
        command_started = time.monotonic_ns()
        driver.set_position(position)
        finished = time.monotonic_ns()
        emit("gripper_completed", request_id=request_id, kind="hold", position=position,
             started_ns=started, finished_ns=finished, elapsed_ms=(finished-started)/1e6,
             command_started_ns=command_started, command_finished_ns=finished,
             sdk_return_code=0, reason=reason)
        commanded = False

    try:
        driver = driver_factory(config)
        metadata = driver.connect()
        if cold_start:
            metadata = _cold_status(metadata)
            power_init_pending = metadata["bootstrap_phase"] == "POWER_OFF"
            observed_ready = metadata["bootstrap_phase"] == "READY"
        emit("gripper_ready", metadata=metadata)
        next_state = time.monotonic()
        while True:
            with epoch.get_lock():
                requested_hold = int(hold_id.value)
                if requested_hold:
                    hold_id.value = 0
                is_closing = bool(closing.value)
            if requested_hold:
                perform_hold(requested_hold, "requested_hold")
                active = None
                continue
            if is_closing:
                break
            try:
                request = commands.get(timeout=.02)
            except queue.Empty:
                if time.monotonic() >= next_state:
                    emit_state()
                    next_state = time.monotonic() + .1
                continue
            active = request
            # Check once before the potentially blocking state query, then again
            # immediately before the action so an expired queued move is skipped.
            if not claim(request):
                cancel(request, "cancelled_or_expired")
                active = None
                continue
            if request["kind"] == "bootstrap":
                if not cold_start:
                    raise PermissionError("Cold-start bootstrap is disabled")
                bootstrap(request)
                active = None
                continue
            if cold_start:
                status = cold_status()
                if status["bootstrap_phase"] != "READY":
                    cancel(request, "bootstrap_required")
                    active = None
                    continue
                _usable_state(status["state"])
            else:
                _usable_state(driver.read_state())
            if not claim(request):
                cancel(request, "cancelled_or_expired")
                active = None
                continue
            started = time.monotonic_ns()
            emit("gripper_started", request_id=request["request_id"], kind="move", position=request["position"], started_ns=started)
            commanded = True
            hold_attempted = False
            command_started = time.monotonic_ns()
            driver.set_position(request["position"])
            finished = time.monotonic_ns()
            emit("gripper_completed", request_id=request["request_id"], kind="move", position=request["position"],
                 started_ns=started, finished_ns=finished, elapsed_ms=(finished-started)/1e6,
                 command_started_ns=command_started, command_finished_ns=finished, sdk_return_code=0)
            emit_state()
            active = None
    except BaseException as exc:
        faulted = True
        try:
            emit("gripper_fault", request_id=None if active is None else active["request_id"],
                 kind=None if active is None else active["kind"], error=f"{type(exc).__name__}: {exc}")
        except Exception:
            pass
    finally:
        # A failed write may already have reached the controller. Quiesce the
        # SDK call first and make one feedback hold attempt before disconnect.
        if faulted and commanded and not hold_attempted and driver is not None:
            try:
                perform_hold(None, "fault_cleanup")
            except Exception as exc:
                try:
                    emit("gripper_fault", request_id=None, kind="hold", error=f"Fault hold failed: {exc}")
                except Exception:
                    pass
        # Report queued requests which can never be started after shutdown.
        while True:
            try:
                cancel(commands.get_nowait(), "worker_closed")
            except queue.Empty:
                break
            except Exception:
                break
        if driver is not None:
            try:
                driver.close()
            except Exception as exc:
                faulted = True
                try:
                    emit("gripper_fault", request_id=None, kind="cleanup", error=f"Worker cleanup failed: {exc}")
                except Exception:
                    pass
        try:
            emit("gripper_closed", clean=not faulted, hold_required=commanded)
            results.close()
            results.join_thread()
        except Exception:
            pass


class GripperWorker:
    """Nonblocking submit/poll and bounded quiescent shutdown.

    ``deadline_ns`` is an absolute PC monotonic timestamp, checked before SDK
    dispatch. ``cancel_pending`` never waits for an in-flight call. Safety holds
    have priority and execute after that call. ``close`` must finish before a
    main-process fallback hold can safely be sent.
    """

    def __init__(self, robot_config, *, motion_enabled=True, startup_timeout_s=3.0,
                 shutdown_timeout_s=3.0, command_timeout_s=3.0, queue_size=4,
                 _driver_factory=None):
        if type(motion_enabled) is not bool:
            raise ValueError("motion_enabled must be a boolean")
        for value in (startup_timeout_s, shutdown_timeout_s, command_timeout_s):
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
                raise ValueError("Worker timeouts must be finite and positive")
        if type(queue_size) is not int or queue_size <= 0:
            raise ValueError("queue_size must be positive")
        self.config = dict(robot_config)
        if type(self.config.get("gripper_cold_start", False)) is not bool:
            raise ValueError("gripper_cold_start must be a boolean")
        self.motion_enabled = motion_enabled
        self.startup_timeout_s = float(startup_timeout_s)
        self.shutdown_timeout_s = float(shutdown_timeout_s)
        self.command_timeout_s = float(command_timeout_s)
        self.queue_size = queue_size
        self.driver_factory = _SDKDriver if _driver_factory is None else _driver_factory
        self.process = None
        self._closed = self._closing = False
        self._failure = None
        self._local = []
        self._inflight = {}
        self._next_id = 1
        self._used_ids = set()
        # Admission happens in this process before the Queue feeder delivers a
        # request. Keep its outcome across polls, including requests the child
        # never receives before a clean shutdown.
        self._requests = {}
        self._last_child_ns = None
        self._dead_reported = False
        self._worker_closed = None
        self.bootstrap_phase = None

    def start(self):
        if not self.motion_enabled:
            raise PermissionError("Gripper worker is disabled in dry-run mode")
        if self.process is not None or self._closed:
            raise RuntimeError("Worker cannot be started twice")
        ctx = mp.get_context("spawn")
        self._commands = ctx.Queue(maxsize=self.queue_size)
        self._results = ctx.Queue(maxsize=128)
        self._epoch = ctx.Value("q", 0, lock=ctx.Lock())
        self._hold_id = ctx.Value("q", 0, lock=False)
        self._stop = ctx.Value("b", 0, lock=False)
        self.process = ctx.Process(target=_worker_main,
            args=(self.config, self._commands, self._results, self._epoch, self._hold_id, self._stop, self.driver_factory),
            name="teleop-gripper", daemon=True)
        self.process.start()
        deadline = time.monotonic() + self.startup_timeout_s
        seen = []
        while time.monotonic() < deadline:
            batch = self.poll()
            seen.extend(batch)
            ready = next((event for event in batch if event["event"] == "gripper_ready"), None)
            if self._failure:
                self._local.extend(seen)
                self.close(hold=False)
                raise RuntimeError(self._failure)
            if ready is not None:
                self._local.extend(seen)
                return dict(ready["metadata"], worker_pid=self.process.pid)
            time.sleep(.01)
        self._local.extend(seen)
        self.close(hold=False)
        raise TimeoutError("Gripper worker startup timed out")

    def _require_running(self):
        if self.process is None or self._closed or self._closing or self._failure or not self.process.is_alive():
            raise RuntimeError(self._failure or "Gripper worker is not running")

    @contextmanager
    def _control_lock(self, timeout=.01):
        lock = self._epoch.get_lock()
        if not lock.acquire(timeout=timeout):
            self._failure = "Gripper control lock timed out"
            self._local.append({"event": "gripper_fault", "kind": "cleanup", "request_id": None,
                                "error": self._failure, "pc_monotonic_ns": time.monotonic_ns()})
            raise TimeoutError(self._failure)
        try:
            yield
        finally:
            lock.release()

    def _request_id(self, requested=None):
        value = self._next_id if requested is None else requested
        if type(value) is not int or value <= 0 or value in self._used_ids:
            raise ValueError("request_id must be a unique positive integer")
        self._next_id = max(self._next_id, value + 1)
        self._used_ids.add(value)
        return value

    def _queued(self, request):
        self._requests[request["request_id"]] = {
            "kind": request["kind"], "position": request.get("position"),
            "started": False, "terminal": None,
        }
        self._local.append(dict(request, event="gripper_queued", pc_monotonic_ns=time.monotonic_ns()))

    def _track_outcomes(self, events):
        for event in events:
            request = self._requests.get(event.get("request_id"))
            if request is None:
                continue
            if event["event"] == "gripper_started":
                request["started"] = True
            elif event["event"] in ("gripper_completed", "gripper_cancelled", "gripper_fault"):
                request["terminal"] = event["event"]

    def _finish_outcomes(self, *, clean):
        events = []
        for request_id, request in self._requests.items():
            if request["terminal"] is not None:
                continue
            fields = dict(request_id=request_id, kind=request["kind"], position=request["position"],
                          pc_monotonic_ns=time.monotonic_ns())
            if clean and not request["started"]:
                event = dict(fields, event="gripper_cancelled", reason="closed_before_delivery")
            else:
                # After an abnormal exit, a missing started event does not prove
                # the SDK never ran: its result feeder may have died with it.
                error = "Gripper request outcome unconfirmed after worker shutdown"
                event = dict(fields, event="gripper_fault", reason="unconfirmed_after_shutdown",
                             outcome="unconfirmed", started_observed=request["started"], error=error)
                self._failure = self._failure or error
            events.append(event)
        self._track_outcomes(events)
        return events

    def submit(self, position, *, deadline_ns, request_id=None):
        if self.config.get("gripper_cold_start", False) and self.bootstrap_phase != "READY":
            raise RuntimeError("Gripper bootstrap is required before ordinary moves")
        return self._submit(position, deadline_ns=deadline_ns, request_id=request_id, kind="move")

    def submit_bootstrap(self, position, *, deadline_ns, request_id=None):
        if not self.config.get("gripper_cold_start", False):
            raise PermissionError("Cold-start bootstrap is disabled")
        return self._submit(position, deadline_ns=deadline_ns, request_id=request_id, kind="bootstrap")

    def _submit(self, position, *, deadline_ns, request_id, kind):
        self._require_running()
        if type(position) is not int or not 1 <= position <= 1000:
            raise ValueError("Gripper position must be an integer in [1,1000]")
        if type(deadline_ns) is not int or deadline_ns <= 0:
            raise ValueError("deadline_ns must be a positive monotonic nanosecond timestamp")
        request_id = self._request_id(request_id)
        with self._control_lock():
            epoch = int(self._epoch.get_obj().value)
        request = {"kind": kind, "request_id": request_id, "position": position,
                   "deadline_ns": deadline_ns, "epoch": epoch}
        try:
            self._commands.put_nowait(request)
        except queue.Full as exc:
            raise RuntimeError("Gripper request queue is full") from exc
        self._queued(request)
        return request_id

    def cancel_pending(self, *, hold=False):
        if self.process is None or self._closed or self._closing or not self.process.is_alive():
            raise RuntimeError("Gripper worker is not running")
        if type(hold) is not bool:
            raise ValueError("hold must be a boolean")
        with self._control_lock():
            self._epoch.get_obj().value += 1
            if hold:
                request_id = self._request_id()
                previous = int(self._hold_id.value)
                self._hold_id.value = request_id
            else:
                return None
        if previous:
            self._local.append({"event": "gripper_cancelled", "request_id": previous, "kind": "hold",
                                "reason": "superseded_hold", "pc_monotonic_ns": time.monotonic_ns()})
        self._queued({"request_id": request_id, "kind": "hold"})
        return request_id

    def submit_hold(self):
        return self.cancel_pending(hold=True)

    def poll(self):
        events, self._local = self._local, []
        if self.process is None or self._closed:
            return events
        while True:
            try:
                event = self._results.get_nowait()
            except queue.Empty:
                break
            self._last_child_ns = time.monotonic_ns()
            events.append(event)
            if self.config.get("gripper_cold_start", False):
                if event["event"] == "gripper_ready":
                    self.bootstrap_phase = event.get("metadata", {}).get("bootstrap_phase")
                elif event["event"] == "gripper_bootstrap_result":
                    self.bootstrap_phase = event.get("phase")
                elif event["event"] == "gripper_state":
                    self.bootstrap_phase = event.get("bootstrap_phase")
            if event["event"] == "gripper_started":
                self._inflight[event["request_id"]] = event
            elif event["event"] in ("gripper_completed", "gripper_cancelled"):
                self._inflight.pop(event["request_id"], None)
            elif event["event"] == "gripper_fault":
                self._failure = event["error"]
            elif event["event"] == "gripper_closed":
                self._worker_closed = event
        now = time.monotonic_ns()
        if not self._failure:
            for request_id, active in self._inflight.items():
                if now - active["started_ns"] > self.command_timeout_s * 1e9:
                    self._failure = "Gripper SDK command timed out"
                    events.append({"event": "gripper_fault", "request_id": request_id, "kind": active["kind"],
                                   "error": self._failure, "reason": "command_timeout", "pc_monotonic_ns": now})
                    break
        if not self._failure and not self._closing and self._last_child_ns is not None and not self._inflight:
            if now - self._last_child_ns > self.command_timeout_s * 1e9:
                self._failure = "Gripper worker stopped reporting state"
                events.append({"event": "gripper_fault", "request_id": None, "kind": None,
                               "error": self._failure, "reason": "worker_unresponsive", "pc_monotonic_ns": now})
        if not self.process.is_alive() and not self._closing and not self._dead_reported:
            self._dead_reported = True
            if not self._failure:
                self._failure = f"Gripper worker exited unexpectedly: {self.process.exitcode}"
                events.append({"event": "gripper_fault", "request_id": None, "kind": None,
                               "error": self._failure, "pc_monotonic_ns": now})
        self._track_outcomes(events)
        return events

    def close(self, *, hold=True, timeout_s=None):
        if self._closed:
            return []
        if type(hold) is not bool:
            raise ValueError("hold must be a boolean")
        if self.process is None:
            self._closed = True
            return []
        timeout_s = self.shutdown_timeout_s if timeout_s is None else timeout_s
        if isinstance(timeout_s, bool) or not isinstance(timeout_s, (int, float)) or not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError("close timeout must be finite and positive")
        # This state transition prevents any subsequent parent submit. A claimed
        # SDK call is allowed to finish, then the priority hold runs before exit.
        self._closing = True
        lock_failed = False
        try:
            with self._control_lock(timeout=min(.01, timeout_s)):
                self._epoch.get_obj().value += 1
                if hold and self.process.is_alive():
                    request_id = self._request_id()
                    previous = int(self._hold_id.value)
                    self._hold_id.value = request_id
                    if previous:
                        self._local.append({"event": "gripper_cancelled", "kind": "hold", "request_id": previous,
                                            "reason": "superseded_hold", "pc_monotonic_ns": time.monotonic_ns()})
                    self._queued({"request_id": request_id, "kind": "hold"})
                self._stop.value = 1
        except TimeoutError:
            # Do not wait forever on a mutex whose owner may have crashed.
            self._stop.value = 1
            lock_failed = True
        deadline = time.monotonic() + timeout_s
        events = []
        while self.process.is_alive() and not lock_failed and time.monotonic() < deadline:
            events.extend(self.poll())
            self.process.join(timeout=.01)
        timed_out = self.process.is_alive()
        if timed_out:
            self.process.terminate()
            self.process.join(timeout=.5)
            if self.process.is_alive():
                self.process.kill()
                self.process.join(timeout=.5)
            events.append({"event": "gripper_shutdown_timeout", "kind": "cleanup", "request_id": None,
                           "error": "Worker did not quiesce/hold/disconnect before shutdown timeout; terminated",
                           "pc_monotonic_ns": time.monotonic_ns()})
        events.extend(self.poll())
        if self.process.is_alive():
            raise RuntimeError("Could not terminate gripper worker; quiescence is unconfirmed")
        clean = (not timed_out and self.process.exitcode == 0 and self._worker_closed is not None
                 and self._worker_closed.get("clean") is True)
        if not timed_out and not clean:
            events.append({"event": "gripper_fault", "kind": "cleanup", "request_id": None,
                           "error": "Worker shutdown did not confirm clean hold/disconnect",
                           "exitcode": self.process.exitcode, "pc_monotonic_ns": time.monotonic_ns()})
        events.extend(self._finish_outcomes(clean=clean))
        self._closed = True
        for stream in (self._commands, self._results):
            stream.cancel_join_thread()
            stream.close()
        self.process.close()
        return events
