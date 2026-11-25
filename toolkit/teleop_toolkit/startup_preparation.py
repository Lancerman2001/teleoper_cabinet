"""One nonblocking MoveJ plus camera prewarm, before teleoperation admission."""
from collections import deque
import time

import numpy as np


class JointStability:
    """A contiguous 200 ms joint feedback window with at most 0.02° motion."""

    def __init__(self):
        self.samples = deque()
        self.last_sample = None

    def observe(self, snapshot, *, eligible=True):
        stamp = snapshot.read_finished_ns
        fresh = 0 <= time.monotonic_ns()-stamp <= 80_000_000
        if (not eligible or not fresh
                or self.last_sample is not None and not 0 < stamp-self.last_sample <= 80_000_000):
            self.samples.clear()
        self.last_sample = stamp
        if not eligible or not fresh:
            return False
        self.samples.append((stamp, snapshot.joint_deg.copy()))
        while len(self.samples) > 3 and stamp-self.samples[1][0] >= 200_000_000:
            self.samples.popleft()
        return (len(self.samples) >= 3 and stamp-self.samples[0][0] >= 200_000_000
                and float(np.ptp([q for _, q in self.samples], axis=0).max()) <= .02)


class InitialPosition:
    def __init__(self, config):
        options = config['control']['initial_position']
        self.target = np.asarray(options['joint_deg'], dtype=float)
        self.speed = options.get('speed_percent', 5)
        self.timeout_s = float(options.get('timeout_s', 60))
        self.tolerance = float(options.get('tolerance_deg', .5))
        self.margin_deg = config['safety'].get('joint_limit_margin_deg', 10)
        self.stability = JointStability()

    def send(self, robot):
        robot.move_initial_joints(self.target, speed_percent=self.speed, margin_deg=self.margin_deg)

    def error_deg(self, snapshot):
        return float(np.max(np.abs(snapshot.joint_deg-self.target)))

    def arrived(self, robot, snapshot):
        stamp = snapshot.read_finished_ns
        if not 0 <= time.monotonic_ns()-stamp <= 80_000_000:
            raise RuntimeError('MoveJ 关节反馈已过期')
        idle = robot.trajectory_idle()
        if time.monotonic_ns()-stamp > 80_000_000:
            raise RuntimeError('MoveJ 关节反馈在轨迹查询期间过期')
        return self.stability.observe(snapshot, eligible=idle and self.error_deg(snapshot) <= self.tolerance)


def prepare_camera_only(recorder, config):
    """The prewarm option also works when motion/automatic homing is disabled."""
    episodes = recorder.episodes
    if episodes is None:
        raise RuntimeError('相机预热要求启用分段录制')
    episodes.prewarm_camera()
    started = time.monotonic()
    timeout = float(config['recording']['episodes'].get('startup_timeout_s', 15))+.25
    while True:
        status = episodes.status
        if status.get('camera_state') == 'ERROR' or status.get('error'):
            raise RuntimeError('相机预热失败：'+str(status.get('error')))
        if status.get('camera_state') == 'READY':
            result = dict(camera_prewarmed=True, recording_started=False, elapsed_s=time.monotonic()-started)
            recorder.metadata['camera_preparation'] = result
            recorder.event(dict(event='camera_preparation_completed', **result))
            print('相机预热完成：当前未录制，按左Trigger开始。', flush=True)
            return result
        if time.monotonic()-started >= timeout:
            raise TimeoutError('相机预热超时')
        time.sleep(1/config['control']['rate_hz'])


def prepare_initial_position(robot, recorder, counters, config):
    position = InitialPosition(config)
    target, speed = position.target, position.speed
    episodes = recorder.episodes
    if episodes is None:
        raise RuntimeError('初始化要求启用相机分段录制')
    recorder.event(dict(event='startup_preparation_started', joint_deg=target.tolist(), speed_percent=speed))
    episodes.prewarm_camera()
    recorder.event(dict(event='initial_movej_requested', joint_deg=target.tolist(),
                        speed_percent=speed, blend=0, connect=0, block=0))
    # An exceptional send result can still mean the controller received MoveJ.
    counters['arm_attempts'] = counters.get('arm_attempts', 0)+1
    counters['initial_movej_attempts'] = counters.get('initial_movej_attempts', 0)+1
    position.send(robot)
    counters['arm_tx'] += 1
    counters['initial_movej_tx'] = counters.get('initial_movej_tx', 0)+1
    recorder.event(dict(event='initial_movej_acknowledged', joint_deg=target.tolist(),
                        physical_arrival_confirmed=False))
    print(f'初始化：MoveJ前往 {target.tolist()}°，速度 {speed}%；相机同时开流预热，不录制。', flush=True)
    started = time.monotonic()
    while True:
        status = episodes.status
        if status.get('camera_state') == 'ERROR' or status.get('error'):
            raise RuntimeError('相机预热失败：'+str(status.get('error')))
        snapshot = robot.read()
        if position.arrived(robot, snapshot) and status.get('camera_state') == 'READY':
            result = dict(joint_deg=snapshot.joint_deg.tolist(), target_joint_deg=target.tolist(),
                          max_error_deg=position.error_deg(snapshot),
                          speed_percent=speed, elapsed_s=time.monotonic()-started,
                          camera_prewarmed=True, recording_started=False)
            recorder.metadata['startup_preparation'] = result
            recorder.event(dict(event='startup_preparation_completed', **result))
            print('初始化完成：机械臂已到初始位置并停稳，相机预热完成；当前未录制，按左Trigger开始。', flush=True)
            return result
        if time.monotonic()-started >= position.timeout_s:
            raise TimeoutError('初始化超时：机械臂尚未确认到位停稳，或相机尚未预热完成')
        time.sleep(1/config['control']['rate_hz'])
