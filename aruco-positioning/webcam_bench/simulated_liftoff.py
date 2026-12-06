"""Vertical-only liftoff model with an in-process commander and no hardware I/O."""

from types import SimpleNamespace


class SimulatedLiftoff:
    STEP_MS = 10
    STEP_S = STEP_MS / 1000
    DEFAULT_BOOST_LIMIT_MS = 100
    MAX_TIMING_MS = 1000
    CLEARANCE_M = .02

    def __init__(self, full_thrust_acceleration_m_s2=8., *, pad_delay_ms=0,
                 boost_limit_ms=DEFAULT_BOOST_LIMIT_MS):
        self.full_thrust_acceleration_m_s2 = full_thrust_acceleration_m_s2
        self.pad_delay_ms = pad_delay_ms
        self.boost_limit_ms = boost_limit_ms
        self.now = 0.
        self.height_m = self.velocity_m_s = self.peak_m = 0.
        self.max_thrust_fraction = self.boost_seconds = 0.
        self.handoff_rise_cm = None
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
            if self.height_m >= self.CLEARANCE_M:
                self.handoff_rise_cm = self.height_m * 100
                self._boost_start_index = None
                self._height_control = True
            elif elapsed_ms >= self.boost_limit_ms:
                self.stop()
                raise RuntimeError('simulated thrust pulse ended before confirming lift')
            return
        if self._height_control:
            # Critically damped position response. The constants describe this model only.
            acceleration = 100 * (self._target_m - self.height_m) - 20 * self.velocity_m_s
        else:
            acceleration = -9.81
        self._integrate(acceleration)

    def _integrate(self, acceleration):
        self.velocity_m_s += acceleration * self.STEP_S
        self.height_m = max(0., self.height_m + self.velocity_m_s * self.STEP_S)
        if self.height_m == 0.:
            self.velocity_m_s = 0.
        self.peak_m = max(self.peak_m, self.height_m)
