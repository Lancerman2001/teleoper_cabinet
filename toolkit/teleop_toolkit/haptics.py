"""Optional haptic notification, isolated from arm control in a child process.

No process/SDK is started unless explicitly enabled and a matching headset
receiver has been installed. A successful SDK send is not proof of vibration.
"""
import json
import math
import multiprocessing as mp
from queue import Empty, Full
import time


def haptic_message(amplitude=.25, duration_ms=100):
    if (isinstance(amplitude,bool) or not isinstance(amplitude,(int,float))
            or not math.isfinite(amplitude) or not 0<=amplitude<=.5
            or type(duration_ms) is not int or not 10<=duration_ms<=200):
        raise ValueError('Haptic impulse requires amplitude 0..0.5 and duration 10..200 ms')
    return json.dumps(dict(functionName='TeleopHapticV1',value=json.dumps(
        dict(protocol=1,hand=1,amplitude=float(amplitude),duration_ms=duration_ms))),separators=(',',':'))


def _haptic_worker(commands, events, device_id, sdk_factory=None):
    sdk=None
    try:
        if sdk_factory is None:
            import xrobotoolkit_sdk as sdk
        else:sdk=sdk_factory()
        sdk.init()
        while True:
            value=commands.get()
            if value is None:break
            sdk.device_control_json(device_id,value)
            try:events.put_nowait(dict(event='haptic_sdk_send_acknowledged',physical_vibration_confirmed=False))
            except Full:pass
    except Exception as exc:
        try:events.put_nowait(dict(event='haptic_unavailable',error=f'{type(exc).__name__}: {exc}'))
        except Full:pass
    finally:
        if sdk is not None:
            try:sdk.close()
            except Exception:pass


class HapticNotifier:
    def __init__(self, config, *, sdk_factory=None):
        self.config=dict(config);self.sdk_factory=sdk_factory
        self.process=self.commands=self.results=None;self.last_sent_ns=None
        self.enabled=bool(config.get('enabled') and config.get('receiver_confirmed') and config.get('device_id'))

    def start(self):
        if not self.enabled:return False
        ctx=mp.get_context('spawn');self.commands=ctx.Queue(maxsize=1);self.results=ctx.Queue(maxsize=8)
        self.process=ctx.Process(target=_haptic_worker,args=(self.commands,self.results,
            self.config['device_id'],self.sdk_factory),name='teleop-haptics',daemon=True)
        self.process.start();return True

    def notify(self, *, strong=False, now_ns=None):
        if self.process is None or not self.process.is_alive():return False
        now_ns=time.monotonic_ns() if now_ns is None else now_ns
        if self.last_sent_ns is not None and now_ns-self.last_sent_ns<750000000:return False
        value=haptic_message(.4 if strong else .25,150 if strong else 80)
        try:self.commands.put_nowait(value)
        except Full:return False
        self.last_sent_ns=now_ns;return True

    def events(self):
        result=[]
        if self.results is not None:
            while True:
                try:result.append(self.results.get_nowait())
                except Empty:break
        return result

    def close(self):
        if self.process is not None:
            try:self.commands.put_nowait(None)
            except Full:pass
            self.process.join(.3)
            if self.process.is_alive():self.process.terminate();self.process.join(.2)
            if self.process.is_alive():self.process.kill();self.process.join(.2)
        for queue in (self.commands,self.results):
            if queue is not None:queue.cancel_join_thread();queue.close()


class J4LimitWarning:
    def __init__(self, lower, upper, margin=12.):
        self.lower,self.upper,self.margin=float(lower),float(upper),float(margin)
        self.near=False;self.last_event_ns=None

    def update(self, j4, now_ns):
        remaining=min(j4-self.lower,self.upper-j4)
        if remaining>self.margin+2.:self.near=False
        if remaining<=self.margin:
            self.near=True
            if self.last_event_ns is None or now_ns-self.last_event_ns>=1000000000:
                self.last_event_ns=now_ns
                return dict(event='j4_limit_warning',j4_deg=float(j4),remaining_deg=float(remaining),
                    command_lower_deg=self.lower,command_upper_deg=self.upper,pc_monotonic_ns=now_ns)
        return None
