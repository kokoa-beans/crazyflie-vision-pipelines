"""User-run, experimental Crazyflie takeoff, position hold, and landing."""

import argparse
from collections import deque
from contextlib import contextmanager
from datetime import datetime
import hashlib
import math
import os
from pathlib import Path
import select
import sys
import time

import numpy as np

from integrated_estimator_bench import LiveCamera, configure_estimator, fresh_position, reset_estimator
from distance_test import CALIBRATION, CALIBRATION_HASH, ROOT
from webcam_bench.extpos_bridge import ExtposBridge, deliver_diagnostic
from webcam_bench.files import safe_new_directory
from webcam_bench.pose import underside_body_in_camera, write_json

sys.path.insert(0, str(ROOT.parent / 'aideck-person-following/tools'))
from flight_emergency_stop import (SafetyGate, ShutdownRequested, StopLatched, is_cut_key,
                                    keyboard_mode, shutdown_signals, supervisor_callbacks)


POSE_TOLERANCE_M = .04
XY_LIMIT_M = .20
MAX_RISE_CM = 25
ASCENT_S = 2.5
HOLD_S = 2.
DESCENT_S = 2.5
STOP_CONFIRM_S = 2.5
CAN_FLY = (1 << 3)
IN_FLIGHT = (1 << 4)
LOCKED = (1 << 6)
HIGH_LEVEL_ACTIVE = (1 << 8)
FAULT_FLAGS = (1 << 5) | LOCKED | (1 << 7) | (1 << 11)


def start_frame(rows, rise_m):
    """Use the upward lens axis and the initial body heading as the local frame."""
    xyz = np.array([row['pose_quality']['translation_m'] for row in rows])
    origin = np.median(xyz, axis=0)
    if np.max(np.linalg.norm(xyz - origin, axis=1)) > .02:
        raise ValueError('keep the tag still at the launch point')
    headings = []
    for row in rows:
        candidates = row['pose']['candidates']
        for candidate in candidates:
            if candidate['reprojection_rms_px'] - candidates[0]['reprojection_rms_px'] >= .25:
                break
            body = underside_body_in_camera(candidate['rotation_vector_rad'])
            if body[2, 2] < math.cos(math.radians(12)):
                raise ValueError('the tag plane and upward camera disagree; level the launch pad and phone')
            heading = body[:2, 0]
            headings.append(heading / np.linalg.norm(heading))
    if not headings:
        raise ValueError('no orientation candidates at launch')
    forward = np.mean(headings, axis=0)
    length = np.linalg.norm(forward)
    if length < .99:
        raise ValueError('the initial tag heading is inconsistent')
    forward /= length
    if np.min(np.asarray(headings) @ forward) < math.cos(math.radians(8)):
        raise ValueError('the initial tag heading is inconsistent')
    x, y = forward
    return dict(origin_marker_camera_m=origin.tolist(),
                camera_to_world_rotation=[[float(x), float(y), 0], [-float(y), float(x), 0], [0, 0, 1]],
                max_abs_world_position_m=[XY_LIMIT_M, XY_LIMIT_M, rise_m + .10],
                alignment_confirmed=True,
                alignment_notes='User-confirmed level phone facing straight up and level centered tag with printed top forward.')


def read_key(fd):
    if not select.select([fd], [], [], 0)[0]:
        return False
    data = os.read(fd, 64)
    if not data or any(is_cut_key(chr(byte)) or byte == 27 for byte in data):
        raise KeyboardInterrupt
    return b't' in data.lower()


def collect_start(camera, fd, rise_m):
    deadline = time.monotonic() + 15
    rows = deque()
    while time.monotonic() < deadline:
        read_key(fd)
        row = camera.next()
        now = time.monotonic()
        if row is not None:
            if fresh_position(row, now) is None or not row.get('pose', {}).get('candidates'):
                rows.clear()
            else:
                if rows and row['host_payload_received_s'] - rows[-1]['host_payload_received_s'] > .25:
                    rows.clear()
                rows.append(row)
        while rows and now - rows[0]['host_payload_received_s'] > 1.5:
            rows.popleft()
        if len(rows) >= 8 and rows[-1]['host_payload_received_s'] - rows[0]['host_payload_received_s'] >= 1:
            return start_frame(rows, rise_m)
        if row is None:
            time.sleep(.01)
    raise TimeoutError('could not acquire a continuous launch reference')


class Demo:
    """Single owner for external-position packets, trajectory commands and stop."""

    def __init__(self, cf, bridge, rise_m, timeout_s, clock=time.monotonic):
        self.cf, self.bridge, self.rise_m, self.timeout_s = cf, bridge, rise_m, timeout_s
        self.clock = clock
        self.gate = SafetyGate(*supervisor_callbacks(cf), clock=clock)
        self.last_pose_s = self.last_digest = self.pose = None
        self.phase, self.phase_s = 'preflight', None
        self.flying_seen, self.healthy_since = False, None
        self.held = False
        self.sent = 0

    def abort(self, reason):
        result = self.gate.cut(reason)
        self.phase = 'killed'
        return result

    def fresh(self, received, age):
        return received is not None and 0 <= self.clock() - received < age

    def feed(self, row):
        if row is None or (row.get('jpeg_sha256') and row['jpeg_sha256'] == self.last_digest):
            return
        result = self.bridge.update(row, self.clock())
        if self.phase != 'preflight' and result['reason'] == 'outside_diagnostic_bounds':
            raise RuntimeError('ArUco position left the demo envelope')
        if not result['bench_eligible']:
            return
        point = result['world_marker_m']
        if self.phase != 'preflight' and point[2] < -POSE_TOLERANCE_M:
            raise RuntimeError('ArUco estimated a position below the launch surface')
        if self.phase == 'preflight':
            deliver_diagnostic(result, self.cf.extpos.send_extpos)
        else:
            self.gate.send_control(lambda: self.cf.extpos.send_extpos(*point))
        self.last_pose_s = row['host_payload_received_s']
        self.last_digest = row.get('jpeg_sha256')
        self.pose = point
        self.sent += 1

    def tick(self, row, state_entry, variance_entry, input_received_s, start=False):
        now = self.clock()
        active = self.phase != 'preflight'
        if active and (not self.fresh(self.last_pose_s, self.timeout_s)
                       or not self.fresh(input_received_s, self.timeout_s)):
            raise RuntimeError('ArUco position or onboard external-position reception timed out')
        state_s, state = state_entry
        if not self.fresh(state_s, .3):
            if active:
                raise RuntimeError('onboard state telemetry timed out')
            self.healthy_since = None
            return
        xyz = [state[f'stateEstimate.{axis}'] for axis in 'xyz']
        speed_z = state['stateEstimate.vz']
        yaw = state['stabilizer.yaw']
        status = state['supervisor.info']
        if status & FAULT_FLAGS or not all(math.isfinite(v) for v in (*xyz, speed_z, yaw)):
            raise RuntimeError('supervisor fault or invalid state estimate')

        if active:
            if (math.hypot(*xyz[:2]) > XY_LIMIT_M or not -POSE_TOLERANCE_M <= xyz[2] <= self.rise_m + .10
                    or abs(yaw) > 30):
                raise RuntimeError('onboard estimate left the demo envelope')
            if not self.gate.service_watchdog():
                raise StopLatched(self.gate.reason)
            self.gate.renew_control_lease()
        elif not self.fresh(self.last_pose_s, .2):
            self.healthy_since = None
        self.feed(row)
        if not active:
            variance_s, variances = variance_entry
            healthy = (self.fresh(self.last_pose_s, .2)
                       and self.fresh(input_received_s, min(.25, self.timeout_s))
                       and self.fresh(variance_s, .4) and all(0 <= value < .01 for value in variances)
                       and max(map(abs, xyz)) < POSE_TOLERANCE_M
                       and max(map(abs, self.pose)) < POSE_TOLERANCE_M
                       and abs(yaw) < 12 and status & CAN_FLY
                       and not status & (IN_FLIGHT | HIGH_LEVEL_ACTIVE))
            if not healthy:
                self.healthy_since = None
            elif self.healthy_since is None:
                self.healthy_since = now
            if start and self.healthy_since is not None and now - self.healthy_since >= 2:
                self.phase, self.phase_s = 'takeoff', now
                self.gate.renew_control_lease()
                if not self.gate.service_watchdog():
                    raise StopLatched(self.gate.reason)
                self.gate.send_control(lambda: self.cf.high_level_commander.takeoff(self.rise_m, ASCENT_S))
            return
        self.flying_seen |= bool(status & IN_FLIGHT)
        elapsed = now - self.phase_s
        if self.phase == 'takeoff' and elapsed >= ASCENT_S:
            height_reached = (self.flying_seen and abs(xyz[2] - self.rise_m) <= POSE_TOLERANCE_M
                              and abs(self.pose[2] - self.rise_m) <= POSE_TOLERANCE_M)
            if height_reached:
                self.phase, self.phase_s = 'hold', now
            elif elapsed >= ASCENT_S + .8:
                if not self.flying_seen:
                    raise RuntimeError('takeoff was not confirmed by the supervisor')
                self.begin_landing(now)
        elif self.phase == 'hold' and elapsed >= HOLD_S:
            self.held = True
            self.begin_landing(now)
        elif self.phase == 'land' and elapsed >= DESCENT_S:
            if (self.flying_seen and self.fresh(self.last_pose_s, .2) and abs(xyz[2]) <= .03
                    and abs(self.pose[2]) <= .03 and abs(speed_z) <= .08):
                self.gate.send_control(self.cf.high_level_commander.stop)
                self.phase, self.phase_s = 'stopping', self.clock()
            elif elapsed >= DESCENT_S + 1:
                raise RuntimeError('landing height was not verified')
        elif self.phase == 'stopping':
            if state_s > self.phase_s and not status & (IN_FLIGHT | HIGH_LEVEL_ACTIVE):
                self.phase = 'landed'
            elif elapsed >= STOP_CONFIRM_S:
                raise RuntimeError('supervisor did not confirm the end of flight')

    def begin_landing(self, now):
        self.gate.send_control(lambda: self.cf.high_level_commander.land(0., DESCENT_S))
        self.phase, self.phase_s = 'land', now


@contextmanager
def telemetry(cf):
    from cflib.crazyflie.log import LogConfig

    state_names = ('stateEstimate.x', 'stateEstimate.y', 'stateEstimate.z', 'stateEstimate.vz',
                   'stabilizer.yaw', 'supervisor.info', 'locSrvZ.tick')
    variance_names = ('kalman.varPX', 'kalman.varPY', 'kalman.varPZ')
    values = dict(state=(None, {}), variance=(None, ()), input_s=None, tick=None)

    def on_state(stamp, data, config):
        now = time.monotonic()
        if data['locSrvZ.tick'] != values['tick']:
            if values['tick'] is not None:
                values['input_s'] = now
            values['tick'] = data['locSrvZ.tick']
        values['state'] = now, data

    def on_variance(stamp, data, config):
        values['variance'] = time.monotonic(), tuple(data[name] for name in variance_names)

    configs = []
    try:
        for name, period, data, callback in (('ArUco demo state', 50, state_names, on_state),
                                               ('ArUco demo variance', 100, variance_names, on_variance)):
            config = LogConfig(name, period)
            for field in data:
                config.add_variable(field)
            config.data_received_cb.add_callback(callback)
            config.error_cb.add_callback(lambda unused, error: values.update(error=error))
            cf.log.add_config(config)
            configs.append(config)
            config.start()
        yield values
    finally:
        for config in configs:
            config.stop()


def run_demo(args, output, report):
    import cflib.crtp
    from cflib.crazyflie import Crazyflie
    from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

    fd = sys.stdin.fileno()
    if hashlib.sha256(CALIBRATION.read_bytes()).hexdigest() != CALIBRATION_HASH:
        raise RuntimeError('the reviewed iPhone calibration differs')
    camera = LiveCamera(output, args.host, args.marker_mm, 'fast')
    camera.cmd.remove('--preview')
    try:
        with keyboard_mode(fd), shutdown_signals():
            camera.start()
            config = collect_start(camera, fd, args.rise_cm / 100)
            report['frame'] = config
            cflib.crtp.init_drivers()
            with SyncCrazyflie(args.uri, cf=Crazyflie(rw_cache=str(output / 'cf_cache'))) as radio:
                cf = radio.cf
                deadline = time.monotonic() + 15
                while not radio.is_params_updated():
                    read_key(fd)
                    if not radio.is_link_open() or time.monotonic() >= deadline:
                        raise TimeoutError('radio or parameter download timed out')
                    time.sleep(.05)
                status = cf.supervisor.read_bitfield()
                if status & (FAULT_FLAGS | IN_FLIGHT | HIGH_LEVEL_ACTIVE) or not status & CAN_FLY:
                    raise RuntimeError('start with an idle Crazyflie in its ready-to-fly state')
                configure_estimator(cf, True, report['parameter_writes'])
                for name in ('kalman.initialX', 'kalman.initialY', 'kalman.initialZ', 'kalman.initialYaw'):
                    if float(cf.param.get_value(name)) != 0:
                        raise RuntimeError(f'{name} must be zero for the launch-relative frame')
                reset_estimator(cf, True, report['parameter_writes'])
                demo = Demo(cf, ExtposBridge(config), args.rise_cm / 100, args.loss_seconds)
                try:
                    with telemetry(cf) as values:
                        try:
                            run_loop(demo, camera, radio, values, fd)
                        except BaseException as error:
                            report['cut'] = demo.abort(f'{type(error).__name__}: {error}')
                            deadline = time.monotonic() + .4
                            while radio.is_link_open() and time.monotonic() < deadline:
                                _, state = values['state']
                                if state.get('supervisor.info', 0) & LOCKED:
                                    report['supervisor_lock_observed'] = True
                                    break
                                time.sleep(.02)
                            raise
                except BaseException as error:
                    if demo.phase not in ('killed', 'landed'):
                        report['cut'] = demo.abort(f'{type(error).__name__}: {error}')
                    raise
                finally:
                    report.update(phase=demo.phase, positions_sent=demo.sent, cut_reason=demo.gate.reason,
                                  hold_completed=demo.held)
    finally:
        camera.close()


def run_loop(demo, camera, radio, values, fd):
    preflight_deadline = time.monotonic() + 30
    previous, ready_shown = None, False
    print('Keep this terminal focused. Enter, Space, Esc, Q or Ctrl+C kills the motors.', flush=True)
    while demo.phase != 'landed':
        start = read_key(fd)
        if not radio.is_link_open() or values.get('error'):
            raise RuntimeError('radio link or onboard logging failed')
        if demo.phase == 'preflight' and time.monotonic() >= preflight_deadline:
            raise TimeoutError('preflight expired before a healthy takeoff request')
        demo.tick(camera.next(), values['state'], values['variance'], values['input_s'], start)
        if demo.phase != previous:
            print(demo.phase.upper(), flush=True)
            previous = demo.phase
        ready = (demo.phase == 'preflight' and demo.healthy_since is not None
                 and time.monotonic() - demo.healthy_since >= 2)
        if ready and not ready_shown:
            print('Estimator is ready. Press T once to take off.', flush=True)
        ready_shown = ready
        time.sleep(.01)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--fly', action='store_true', help='enable interactive hardware mode')
    parser.add_argument('--uri', help='explicit Crazyradio URI')
    parser.add_argument('--host', default='172.20.10.1')
    parser.add_argument('--marker-mm', type=float, required=True, help='measured black-square side in mm')
    parser.add_argument('--rise-cm', type=float, required=True, help='chosen rise above the launch surface')
    parser.add_argument('--loss-seconds', type=float, default=.5, help='tracking-loss cutoff in seconds')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if not math.isfinite(args.marker_mm) or args.marker_mm <= 0:
        parser.error('marker size must be positive')
    if not .08 <= args.rise_cm / 100 <= MAX_RISE_CM / 100:
        parser.error(f'rise must be between 8 and {MAX_RISE_CM} cm for this low demo')
    if not .2 <= args.loss_seconds <= .8:
        parser.error('loss timeout must be between 0.2 and 0.8 seconds')
    if args.fly and (not sys.stdin.isatty() or not args.uri or not args.uri.startswith('radio://')):
        parser.error('flight mode requires an interactive terminal and an explicit radio URI')

    stamp = datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    output = safe_new_directory(args.output or ROOT / 'data' / f'aruco-hover-{stamp}')
    report = dict(status='planned', rise_cm=args.rise_cm, loss_seconds=args.loss_seconds,
                  parameter_writes=[], source_exposure_time_known=False, supervisor_lock_observed=False)
    if args.fly:
        try:
            print('Use a level, stable launch surface with the underside tag visible from the upward-facing phone.')
            print('Center the tag under the body, printed top toward the nose. Keep the flight area clear.')
            print('A tracking-loss or keyboard kill cuts motor power. Normal completion lands first.', flush=True)
            if input('Type ready to start preflight, or anything else to cancel: ').strip().lower() != 'ready':
                raise KeyboardInterrupt
            run_demo(args, output, report)
            report['status'] = 'completed' if report['hold_completed'] else 'landed_before_hold'
        except (KeyboardInterrupt, ShutdownRequested):
            report['status'] = 'operator_stopped'
        except Exception as error:
            report.update(status='failed', error=f'{type(error).__name__}: {error}')
            print(report['error'], file=sys.stderr)
    write_json(output / 'summary.json', report)
    print(f"Demo {report['status']}: {output}")
    return 0 if report['status'] in ('planned', 'completed') else 1


if __name__ == '__main__':
    raise SystemExit(main())
