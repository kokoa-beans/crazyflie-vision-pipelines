"""Vertical-only liftoff model with an in-process commander and no hardware I/O."""

from collections import deque
from types import SimpleNamespace


class SimulatedLiftoff:
    STEP_MS = 10
    STEP_S = STEP_MS / 1000
    DEFAULT_BOOST_LIMIT_MS = 500
    MAX_TIMING_MS = 1000
    CLEARANCE_M = .01
    MAX_RISE_M = .05
    AGREEMENT_M = .012
    FRAME_MAX_AGE_MS = 60
    TRACKING_LIMIT_MS = 75

    def __init__(self, full_thrust_acceleration_m_s2=4.3, *, pad_delay_ms=0,
                 boost_limit_ms=DEFAULT_BOOST_LIMIT_MS, frame_delay_ms=0, drop_frames=False, camera_bias_m=0.):
        self.full_thrust_acceleration_m_s2 = full_thrust_acceleration_m_s2
        self.pad_delay_ms = pad_delay_ms
        self.boost_limit_ms = boost_limit_ms
        self.frame_delay_ms, self.drop_frames, self.camera_bias_m = frame_delay_ms, drop_frames, camera_bias_m
        self.now = 0.
        self.height_m = self.velocity_m_s = self.peak_m = 0.
        self.max_thrust_fraction = self.boost_seconds = 0.
        self.handoff_rise_cm = None
        self.events = {}
        self.outcome = None
        self._camera_frames = deque()
        self._last_frame_index = None
        self._last_frame_ms = 0
        self._clearance_frames = 0
        self._step_index = 0
        self._boost_start_index = None
        self._target_m = None
        self._height_control = False
        self.high_level_commander = SimpleNamespace(takeoff=self.takeoff, land=self.land, stop=self.stop)
        self.extpos = SimpleNamespace(send_extpos=lambda *_: None)
        self.supervisor = SimpleNamespace(send_emergency_stop=self.stop, send_emergency_stop_watchdog=lambda: None)

    @property
    def height_control_active(self):
        return self._height_control

    def takeoff(self, height_m, _duration_s):
        # The fake commander handles the takeoff request locally with a direct thrust pulse.
        self._boost_start_index = self._step_index
        self.events['boost_start_s'] = self.now
        self._target_m = height_m

    def land(self, height_m, _duration_s):
        self._target_m = height_m

    def stop(self):
        self._boost_start_index = None
        self._height_control = False

    def step(self, index):
        self._step_index = index
        self.now = index * self.STEP_S
        if self._boost_start_index is not None:
            elapsed_ms = (index - self._boost_start_index) * self.STEP_MS
            self.boost_seconds = elapsed_ms / 1000
            self.max_thrust_fraction = 1.
            if elapsed_ms > self.pad_delay_ms:
                self._integrate(self.full_thrust_acceleration_m_s2)
            if elapsed_ms >= self.boost_limit_ms:
                self._abort_boost('deadline_expired')
            if self.height_m >= self.MAX_RISE_M or self.velocity_m_s >= .4:
                self._abort_boost('flight_envelope')
            if elapsed_ms - self._last_frame_ms >= self.TRACKING_LIMIT_MS:
                self._abort_boost('tracking_lost')
            self._process_camera(index, elapsed_ms)
            return
        if self._height_control:
            # Critically damped position response. The constants describe this model only.
            acceleration = 100 * (self._target_m - self.height_m) - 20 * self.velocity_m_s
        else:
            acceleration = -9.81
        self._integrate(acceleration)

    def _process_camera(self, index, elapsed_ms):
        if not self.drop_frames:
            self._camera_frames.append((index, elapsed_ms, self.height_m + self.camera_bias_m))
        if not self._camera_frames or elapsed_ms - self._camera_frames[0][1] < self.frame_delay_ms:
            return
        frame_index, observed_ms, camera_rise = self._camera_frames.popleft()
        if elapsed_ms - observed_ms >= self.FRAME_MAX_AGE_MS:
            return
        if abs(camera_rise - self.height_m) > self.AGREEMENT_M:
            self._abort_boost('height_disagreement')
        if self._last_frame_index is None or frame_index != self._last_frame_index + 1:
            self._clearance_frames = 0
        self._last_frame_index, self._last_frame_ms = frame_index, elapsed_ms
        if min(camera_rise, self.height_m) < self.CLEARANCE_M:
            self._clearance_frames = 0
            return
        self._clearance_frames += 1
        if self._clearance_frames == 2:
            self.events.update(clearance_confirmed_s=self.now, boost_end_s=self.now)
            self.outcome = 'clearance_confirmed'
            self.handoff_rise_cm = self.height_m * 100
            self._boost_start_index = None
            self._height_control = True

    def _abort_boost(self, reason):
        self.events['boost_end_s'] = self.now
        self.outcome = reason
        self.stop()
        raise RuntimeError(f'simulated liftoff aborted ({reason})')

    def _integrate(self, acceleration):
        self.velocity_m_s += acceleration * self.STEP_S
        self.height_m = max(0., self.height_m + self.velocity_m_s * self.STEP_S)
        if self.height_m == 0.:
            self.velocity_m_s = 0.
        self.peak_m = max(self.peak_m, self.height_m)
