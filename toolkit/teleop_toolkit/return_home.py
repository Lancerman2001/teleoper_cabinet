"""Single-press runtime return using the startup MoveJ target and feedback."""
import time

from .startup_preparation import InitialPosition, JointStability


class ReturnHome:
    def __init__(self, config):
        keys = config['recording']['episodes']
        self.press = keys.get('press_threshold', .55)
        self.release = keys.get('release_threshold', .2)
        self.timeout_ns = int(config['safety']['xr_timeout_ms'] * 1e6)
        self.request_timeout_ns = int(config['safety'].get('stop_confirmation_timeout_s', 1.) * 1e9) + 200_000_000
        self.config = config
        self.stationary = JointStability()
        self.requested_ns = None
        self.request_interrupted = False
        self.position = None
        self.started_ns = None
        self.stop_reason = None
        self.armed = self.edge = False
        self.sample_valid = False
        self.last_stamp = self.last_fresh_ns = None

    @property
    def active(self):
        return self.started_ns is not None

    def input_fresh(self, now_ns):
        return (self.last_fresh_ns is not None
                and 0 <= now_ns-self.last_fresh_ns <= self.timeout_ns)

    def observe_left(self, sample, now_ns):
        self.sample_valid = False
        if isinstance(sample, dict) and sample.get('coherence_miss') is True:
            # Discard mixed XR values. A previous good sample can keep a
            # running MoveJ alive until the normal input deadline expires.
            return
        try:
            stamp, received = sample['timestamp_ns'], sample['pc_read_ns']
            grip = sample['grip']
            if (sample.get('valid') is not True or type(stamp) is not int or stamp <= 0
                    or type(received) is not int or not 0 <= now_ns-received <= self.timeout_ns
                    or not 0 <= grip <= 1 or sample.get('return_home_pose') is None):
                raise ValueError
            conflict = sample['trigger'] > self.release or sample['x'] or sample['y']
        except (KeyError, TypeError, ValueError):
            self.armed = self.edge = False
            self.last_fresh_ns = None
            self.request_interrupted = self.requested_ns is not None
            return
        if self.last_stamp is not None and stamp < self.last_stamp:
            self.armed = self.edge = False
            self.last_stamp, self.last_fresh_ns = stamp, None
            self.request_interrupted = self.requested_ns is not None
            return
        if self.last_fresh_ns is not None and not self.input_fresh(now_ns):
            self.armed = self.edge = False
            if self.active or self.requested_ns is not None:
                return
        self.sample_valid = True
        if stamp == self.last_stamp:
            return
        self.last_stamp, self.last_fresh_ns = stamp, received
        if conflict:
            self.armed = self.edge = False
            self.request_interrupted = self.requested_ns is not None
        elif grip <= self.release:
            # A second poll in the same tick can see the release of a tap.
            # Keep its rising edge until the runtime has considered it.
            self.armed = True
        elif grip >= self.press and self.armed:
            self.armed, self.edge = False, True

    def update_request(self, recorder, now_ns, *, controls_ready):
        input_ready = controls_ready and self.input_fresh(now_ns) and not self.request_interrupted
        self.request_interrupted = False
        if self.requested_ns is not None:
            if not input_ready or now_ns-self.requested_ns >= self.request_timeout_ns:
                recorder.event(dict(event='return_home_request_cancelled', requested_ns=self.requested_ns,
                                    reason='controls_changed' if not input_ready else 'waiting_for_stop_timeout'))
                self.requested_ns = None
        elif self.edge:
            if input_ready:
                self.requested_ns = now_ns
                recorder.event(dict(event='return_home_requested'), now_ns)
            else:
                recorder.event(dict(event='return_home_ignored', reason='controls_or_arm_not_ready'))
                print('回位未启动。请松开右手按键、摇杆回中，再按左 Grip。', flush=True)

    def start(self, robot, recorder, counters):
        self.position = InitialPosition(self.config)
        self.started_ns = time.monotonic_ns()
        recorder.event(dict(event='return_home_started', joint_deg=self.position.target.tolist(),
                            speed_percent=self.position.speed, requested_ns=self.requested_ns), self.started_ns)
        self.requested_ns = None
        counters['arm_attempts'] = counters.get('arm_attempts', 0)+1
        self.position.send(robot)
        counters['arm_tx'] += 1
        recorder.event(dict(event='return_home_movej_acknowledged'))
        print('左 Grip 已触发回位。', flush=True)

    def finish(self, recorder, reason):
        recorder.event(dict(event='return_home_finished', reason=reason,
                            started_ns=self.started_ns), time.monotonic_ns())
        self.started_ns = None
        self.stop_reason = None
        self.position = None
        self.stationary = JointStability()

    def stop_condition(self, now_ns):
        if not self.input_fresh(now_ns):
            return 'left_controller_input_stale'
        if now_ns-self.started_ns >= self.position.timeout_s * 1e9:
            return 'return_home_timeout'
        return None
