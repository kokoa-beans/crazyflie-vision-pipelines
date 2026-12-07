"""User-run Crazyflie hover demo and propellers-off checks."""

import argparse
from collections import deque
from contextlib import contextmanager
import csv
from datetime import datetime
from functools import partial
import hashlib
import json
import math
import os
from pathlib import Path
import select
import struct
import subprocess
import sys
import time

import numpy as np

from integrated_estimator_bench import LiveCamera, configure_estimator, fresh_position, reset_estimator
from distance_test import CALIBRATION, CALIBRATION_HASH, ROOT
from webcam_bench.bench_cues import StageGuide
from webcam_bench.extpos_bridge import ExtposBridge, deliver_diagnostic
from webcam_bench.files import safe_new_directory
from webcam_bench.hover_video import SAMPLE_INTERVAL_S, export_hover_video
from webcam_bench.launch_telemetry import LaunchTrace
from webcam_bench.pose import underside_body_in_camera, write_json
from webcam_bench.preview_snapshot import PREVIEW_FILENAME
from webcam_bench.simulated_liftoff import SimulatedLiftoff

sys.path.insert(0, str(ROOT.parent / 'aideck-person-following/tools'))
from flight_emergency_stop import (SafetyGate, ShutdownRequested, StopLatched, is_cut_key,
                                    keyboard_mode, shutdown_signals, supervisor_callbacks)


POSE_TOLERANCE_M = .04
DEFAULT_RADIO_URI = 'radio://0/90/2M/E7E7E7E704'
START_TRACKING_S = 1.
BENCH_START_TRACKING_S = 5.
BENCH_PHOTO_INTERVAL_S = 1.
VERTICAL_SWEEP_S = 30.
START_RADIUS_M = .02
START_TILT_DEG = 12
XY_LIMIT_M = .20
MAX_RISE_CM = 25
ASCENT_S = 2.5
FASTER_ASCENT_S = 2.
HEIGHT_SETTLE_S = .25
HEIGHT_FRAME_GAP_S = .2
HEIGHT_SETTLE_RANGE_M = .02
HEIGHT_SETTLE_SPEED_M_S = .08
HOLD_S = 2.
DESCENT_S = 2.5
STOP_CONFIRM_S = 2.5
LIFTOFF_PULSE_LIMIT_MS = 500
LIFTOFF_PULSE_LIMIT_US = LIFTOFF_PULSE_LIMIT_MS * 1000
LIFTOFF_CUTOFF_TELEMETRY_TOLERANCE_US = 2_000
LIFTOFF_STATUS_TIMEOUT_S = (LIFTOFF_PULSE_LIMIT_MS + 200) / 1000
LIFTOFF_TRACE_SAMPLES = 96
LIFTOFF_FIELD = 'stabilizer.liftPulse'
LIFTOFF_FRAME_MAX_AGE_US = 60_000
LIFTOFF_START_WAIT_S = .1
LIFTOFF_COMPARISON_PERIOD_MS = 10
LIFTOFF_REPORT_FIELDS = tuple(f'arucoLift.{field}' for field in
                               ('requestId', 'result', 'startUs', 'endUs', 'clearUs'))
LIFTOFF_COMPARISON_FIELDS = tuple(f'arucoCmp.{field}' for field in
                                  ('revBegin', 'requestId', 'frameIdx', 'comparedUs', 'ageUs',
                                   'cameraRise', 'onboardRise', 'revEnd'))
LIFTOFF_TERMINAL = {2: 'clearance_confirmed', 3: 'deadline_expired', 4: 'tracking_lost',
                    5: 'height_disagreement', 6: 'flight_envelope', 7: 'interrupted'}
LIFTOFF_TIME_UNSET = 0xFFFFFFFF
CAN_FLY = (1 << 3)
IN_FLIGHT = (1 << 4)
LOCKED = (1 << 6)
HIGH_LEVEL_ACTIVE = (1 << 8)
FAULT_FLAGS = (1 << 5) | LOCKED | (1 << 7) | (1 << 11)
MOTOR_FIELDS = tuple(f'motor.m{index}' for index in range(1, 5))
LIFT_FIELDS = ('stateEstimate.z', 'ctrltarget.z', 'stabilizer.thrust', *MOTOR_FIELDS)
LIFT_PERIOD_MS = 50
BENCH_TITLES = {'axes': 'Vertical position check', 'manual': 'Manual stop check',
                'tracking': 'Tracking-loss check', 'watchdog': 'Onboard watchdog check',
                'liftoff': 'Onboard liftoff pulse check'}
WAITING_FOR_LAUNCH_FRAME = ('WAITING FOR FRESH FRAME', 'Keep still. Press Q to stop the run.', 'amber')


class KeyboardCut(KeyboardInterrupt):
    pass


class TrackingLost(RuntimeError):
    pass


class OnboardLimit(RuntimeError):
    def __init__(self, phase, host_s, xyz, yaw, violations):
        self.details = dict(phase=phase, state_host_s=host_s, onboard_xyz_m=xyz, onboard_yaw_deg=yaw)
        super().__init__(' • '.join(violations))


class StartReferenceError(ValueError):
    def __init__(self, message, title, hint):
        super().__init__(message)
        self.title = title
        self.hint = hint


class HoverGuide(StageGuide):
    def __init__(self, output, bench=None):
        super().__init__(output, camera_preview=Path(output) / 'camera' / PREVIEW_FILENAME,
                         keep_above=bench is not None)
        self.title = BENCH_TITLES[bench] if bench else 'ArUco-guided hover'

    def cue(self, action, instruction, *, stage='', color='blue', number='',
            feed='POSITION FEED OFF', finished=False, progress=None, detail=''):
        self.show(action, instruction, stage=stage or self.title, color=color,
                  number=number, feed=feed, finished=finished, stop_button=True, progress=progress, detail=detail)

    def check(self):
        if self.stop.exists():
            raise KeyboardCut('cue window stop')
        super().check()

    def finish_bench(self, report):
        passed = report['status'] == 'bench_passed'
        stopped = report['status'] == 'operator_stopped'
        action = 'CHECK PASSED' if passed else 'CHECK STOPPED' if stopped else 'CHECK FAILED'
        instruction = 'The session report is ready.'
        if passed and 'vertical_sweep' in report:
            instruction = 'The drone’s height estimate followed the camera through the sweep.'
        elif report.get('zero_motor_pwm_observed'):
            instruction = 'The Crazyflie reported zero motor output and a locked supervisor.'
        if report.get('error'):
            instruction = report['error'].split(': ', 1)[-1]
        self.cue(action, instruction, color='green' if passed else 'red',
                 feed='Summary path printed in the terminal', finished=True)

    def finish_flight(self, report):
        status = report['status']
        landed = status in ('completed', 'landed_before_hold')
        if landed:
            action = 'LANDED'
            instruction = ('The Crazyflie confirmed landing after the hover.' if status == 'completed'
                           else 'The Crazyflie confirmed landing before the hover was completed.')
        elif status == 'operator_stopped':
            action = 'SESSION STOPPED'
            instruction = 'The operator stopped the session.'
        else:
            action = 'HOVER STOPPED'
            instruction = report['error'].split(': ', 1)[-1]
            instruction = {
                'ArUco position timed out': 'The camera stopped providing usable tag positions.',
                'onboard external-position reception timed out': 'The Crazyflie stopped reporting new camera position updates.',
            }.get(instruction, instruction)
        if report.get('phase') == 'killed':
            instruction += (' The Crazyflie reported a motor lock.' if report['supervisor_lock_observed']
                            else ' Emergency motor stop requested.')
        self.cue(action, instruction, color='green' if landed else 'red',
                 feed='Session folder printed in the terminal', finished=True)


def read_controls(fd, guide):
    if guide is not None:
        guide.check()
    return read_key(fd)


def tracking_status(demo, values):
    state_s, _ = values['state']
    camera = 'tracking' if demo.fresh(demo.last_pose_s, .2) else 'waiting for tag'
    if demo.fresh(values['input_s'], .25):
        radio = 'receiving positions'
    elif demo.fresh(state_s, .3):
        radio = 'connected, waiting for positions'
    else:
        radio = 'waiting for telemetry'
    return f'Camera {camera}  •  Crazyflie {radio}'


def tag_heading(rows):
    headings = []
    for row in rows:
        candidates = row['pose']['candidates']
        for candidate in candidates:
            if candidate['reprojection_rms_px'] - candidates[0]['reprojection_rms_px'] >= .25:
                break
            body = underside_body_in_camera(candidate['rotation_vector_rad'])
            if body[2, 2] < math.cos(math.radians(START_TILT_DEG)):
                tilt = math.degrees(math.acos(np.clip(body[2, 2], -1, 1)))
                raise StartReferenceError(f'The tag looks tilted {tilt:.1f}° relative to the camera. '
                                          f'The level check allows {START_TILT_DEG}°.',
                                          'TAG LOOKS TILTED',
                                          'Point the phone camera straight up. Rest the drone level with the flat tag facing straight down.')
            heading = body[:2, 0]
            headings.append(heading / np.linalg.norm(heading))
    unclear_direction = 'The camera is unsure which way the drone is pointing. Keep the tag flat and the nose still.'
    if not headings:
        raise StartReferenceError('No tag orientation candidates at launch.', 'DRONE DIRECTION UNCLEAR', unclear_direction)
    forward = np.mean(headings, axis=0)
    length = np.linalg.norm(forward)
    if length < .99:
        raise StartReferenceError('The initial tag heading is inconsistent.', 'DRONE DIRECTION UNCLEAR', unclear_direction)
    forward /= length
    if np.min(np.asarray(headings) @ forward) < math.cos(math.radians(8)):
        raise StartReferenceError('The initial tag heading is inconsistent.', 'DRONE DIRECTION UNCLEAR', unclear_direction)
    return forward


def start_frame(rows, rise_m, *, vertical_sweep=False):
    """Use the upward lens axis and the initial body heading as the local frame."""
    xyz = np.array([row['pose_quality']['translation_m'] for row in rows])
    origin = np.median(xyz, axis=0)
    radius = np.max(np.linalg.norm(xyz - origin, axis=1))
    if radius > START_RADIUS_M:
        raise StartReferenceError(f'Estimated position shifted {radius * 100:.1f} cm from its center.',
                                  'KEEP THE DRONE STILL',
                                  'The camera thinks the drone moved. Rest it on a support and keep the phone still.')
    x, y = tag_heading(rows)
    # The hand-carried sweep uses the existing diagnostic translation bounds.
    limits = [.75, .75, .75] if vertical_sweep else [XY_LIMIT_M, XY_LIMIT_M, rise_m + .10]
    return dict(origin_marker_camera_m=origin.tolist(),
                camera_to_world_rotation=[[float(x), float(y), 0], [-float(y), float(x), 0], [0, 0, 1]],
                max_abs_world_position_m=limits, alignment_confirmed=True,
                alignment_notes='User-confirmed level phone facing straight up and level centered tag with printed top forward.',
                start_z_span_m=float(np.ptp(xyz[:, 2])))


def read_key(fd):
    if not select.select([fd], [], [], 0)[0]:
        return False
    data = os.read(fd, 64)
    if not data:
        raise KeyboardInterrupt
    if any(is_cut_key(chr(byte)) or byte == 27 for byte in data):
        raise KeyboardCut('terminal kill key')
    return b't' in data.lower()


def collect_start(camera, fd, rise_m, guide=None, reference=None, *, bench=False, vertical_sweep=False):
    steady_s = BENCH_START_TRACKING_S if bench else START_TRACKING_S
    rows = deque()
    frames = detected_frames = 0
    longest = 0.
    detected = False
    last_received = None
    last_rejection = None
    last_terminal_status = None
    while True:
        read_controls(fd, guide)
        row = camera.next()
        now = time.monotonic()
        if row is not None:
            frames += 1
            detected = row.get('marker', {}).get('detected') is True
            detected_frames += detected
            last_received = row['host_payload_received_s']
            if fresh_position(row, now) is None or not row.get('pose', {}).get('candidates'):
                rows.clear()
                last_rejection = None
            else:
                if rows and not 0 < last_received - rows[-1]['host_payload_received_s'] <= .25:
                    rows.clear()
                rows.append(row)
        if rows and now - rows[-1]['host_payload_received_s'] > .25:
            rows.clear()
            last_rejection = None
        while rows and now - rows[0]['host_payload_received_s'] > steady_s + .5:
            rows.popleft()
        while len(rows) > 8 and rows[-1]['host_payload_received_s'] - rows[1]['host_payload_received_s'] >= steady_s:
            rows.popleft()
        span = rows[-1]['host_payload_received_s'] - rows[0]['host_payload_received_s'] if rows else 0.
        ready = len(rows) >= 8 and span >= steady_s
        if row is not None and rows and (bench or ready):
            try:
                config = start_frame(rows, rise_m, vertical_sweep=vertical_sweep)
            except StartReferenceError as error:
                last_rejection = error
                if bench:
                    rows.clear()
                    span = 0.
            else:
                last_rejection = None
                if ready:
                    if reference is not None:
                        reference.update(frames=frames, detected_frames=detected_frames,
                                         longest_usable_s=max(longest, span), required_steady_s=steady_s)
                    return config
        longest = max(longest, span)
        if reference is not None:
            reference.update(frames=frames, detected_frames=detected_frames,
                             longest_usable_s=longest, required_steady_s=steady_s)
        if last_received is None or now - last_received > .25:
            action, instruction = 'WAITING FOR VIDEO', 'Check that DroidCam is open and USB tethering is on.'
        elif last_rejection is not None:
            action, instruction = last_rejection.title, last_rejection.hint
        elif rows and now - rows[-1]['host_payload_received_s'] <= .2:
            action, instruction = 'HOLD STILL', 'Keep the tag level and in the same spot until tracking is confirmed.'
        elif detected:
            action = 'CHECK THE TAG'
            instruction = 'The camera can see the tag but cannot tell where it is. Show all four corners and move away from glare.'
        else:
            action, instruction = 'FIND THE TAG', 'Center the entire underside tag above the lens, facing the phone.'
        progress = span if action == 'HOLD STILL' else 0.
        if guide is not None:
            guide.cue(action, instruction, progress=(math.floor(progress * 10) / 10, steady_s),
                      feed='Connects when the bar fills')
        else:
            status = (action, math.floor(progress))
            if status != last_terminal_status:
                print(f'{action} | {instruction} ({status[1]}/{steady_s:.0f} s steady)', flush=True)
                last_terminal_status = status
        if row is None:
            camera.wait_for_update(fd)


class Demo:
    """Single owner for external-position packets, trajectory commands and stop."""

    def __init__(self, cf, bridge, rise_m, timeout_s, clock=time.monotonic, *,
                 ascent_s=ASCENT_S, trace=None, onboard_liftoff=None):
        self.cf, self.bridge, self.rise_m, self.timeout_s = cf, bridge, rise_m, timeout_s
        self.ascent_s = ascent_s
        self.clock = clock
        self.trace = trace
        self.onboard_liftoff = onboard_liftoff
        self.gate = SafetyGate(*supervisor_callbacks(cf), clock=clock)
        self.last_pose_s = self.last_digest = self.pose = None
        self.launch_frame_usable = False
        self.start_request_until = None
        self.phase, self.phase_s = 'preflight', None
        self.takeoff_host_s = self.hover_entry_host_s = None
        self.flying_seen, self.healthy_since = False, None
        self.height_samples = deque()
        self.held = False
        self.sent = 0

    def abort(self, reason):
        result = self.gate.cut(reason)
        self.phase = 'killed'
        return result

    def fresh(self, received, age):
        return received is not None and 0 <= self.clock() - received < age

    def ready_to_start(self, now):
        return (self.phase == 'preflight' and self.healthy_since is not None
                and now - self.healthy_since >= 2
                and (self.onboard_liftoff is None
                     or (self.launch_frame_usable and self.fresh(self.last_pose_s, .2))))

    def cancel_start_request(self):
        if self.start_request_until is not None:
            self.start_request_until = None
            print('Start canceled. Wait for READY and press T again.', flush=True)

    def accept_start_request(self, pressed, start_allowed):
        now = self.clock()
        if not start_allowed or not self.ready_to_start(now):
            self.cancel_start_request()
            return False
        if self.onboard_liftoff is None:
            return pressed
        if self.start_request_until is not None and now >= self.start_request_until:
            self.cancel_start_request()
        if pressed and self.start_request_until is None:
            self.start_request_until = now + LIFTOFF_START_WAIT_S
        if self.start_request_until is None or not self.fresh(self.last_pose_s, LIFTOFF_FRAME_MAX_AGE_US / 1_000_000):
            return False
        self.start_request_until = None
        return True

    def feed(self, row):
        if row is None or (row.get('jpeg_sha256') and row['jpeg_sha256'] == self.last_digest):
            return
        now = self.clock()
        if self.onboard_liftoff is not None and self.phase in ('takeoff', 'hold'):
            received = row.get('host_payload_received_s')
            if not isinstance(received, (int, float)) or not 0 <= now - received < LIFTOFF_FRAME_MAX_AGE_US / 1_000_000:
                return
        result = self.bridge.update(row, now)
        if self.phase == 'preflight' and result['reason'] != 'old_or_duplicate_frame':
            self.launch_frame_usable = result['bench_eligible']
        if self.phase != 'preflight' and result['reason'] == 'outside_diagnostic_bounds':
            raise RuntimeError('ArUco position left the demo envelope')
        use_timed_position = (self.onboard_liftoff is not None and self.onboard_liftoff.ack_s is not None
                              and self.phase in ('takeoff', 'hold', 'bench_motor'))
        if not result['bench_eligible']:
            if use_timed_position and result['reason'] in ('XYZ_rejected', 'invalid_XYZ'):
                self.gate.send_control(lambda: self.onboard_liftoff.offer_frame(row, None, self.clock()))
            return
        point = result['world_marker_m']
        if self.phase != 'preflight' and point[2] < -POSE_TOLERANCE_M:
            raise RuntimeError('ArUco estimated a position below the launch surface')
        if self.phase == 'preflight':
            deliver_diagnostic(result, self.cf.extpos.send_extpos)
        elif use_timed_position:
            if not self.gate.send_control(lambda: self.onboard_liftoff.offer_frame(row, point, self.clock())):
                return
        else:
            self.gate.send_control(lambda: self.cf.extpos.send_extpos(*point))
        self.last_pose_s = row['host_payload_received_s']
        self.last_digest = row.get('jpeg_sha256')
        self.pose = point
        self.sent += 1
        if self.trace is not None:
            self.trace.record('aruco_sent', self.clock(), phase=self.phase, xyz_m=point,
                              capture_index=row['capture_index'], camera_host_s=self.last_pose_s,
                              camera_pose_ready_s=row.get('host_processing_finished_s'), timed_xyz=use_timed_position)
        return True

    def height_settled(self, row, accepted, z, speed_z, status):
        samples = self.height_samples
        if (not status & IN_FLIGHT or abs(z - self.rise_m) > POSE_TOLERANCE_M
                or abs(speed_z) > HEIGHT_SETTLE_SPEED_M_S
                or not self.fresh(self.last_pose_s, HEIGHT_FRAME_GAP_S)
                or (row is not None and not accepted)):
            samples.clear()
            return False
        if not accepted:
            return False
        height = self.pose[2]
        if abs(height - self.rise_m) > POSE_TOLERANCE_M:
            samples.clear()
            return False
        if samples and self.last_pose_s - samples[-1][0] >= HEIGHT_FRAME_GAP_S:
            samples.clear()
        samples.append((self.last_pose_s, height))
        heights = [sample_height for _, sample_height in samples]
        if max(heights) - min(heights) > HEIGHT_SETTLE_RANGE_M:
            samples.clear()
            samples.append((self.last_pose_s, height))
        return self.last_pose_s - samples[0][0] >= HEIGHT_SETTLE_S

    def tick(self, row, state_entry, variance_entry, input_received_s, start=False, *, bench_motor=False,
             start_allowed=True):
        now = self.clock()
        active = self.phase != 'preflight'
        if active and not self.fresh(self.last_pose_s, self.timeout_s):
            raise TrackingLost('ArUco position timed out')
        if active and not self.fresh(input_received_s, self.timeout_s):
            raise TrackingLost('onboard external-position reception timed out')
        state_s, state = state_entry
        if not self.fresh(state_s, .3):
            if active:
                raise RuntimeError('onboard state telemetry timed out')
            self.healthy_since = None
            self.cancel_start_request()
            return
        xyz = [state[f'stateEstimate.{axis}'] for axis in 'xyz']
        speed_z = state['stateEstimate.vz']
        yaw = state['stabilizer.yaw']
        status = state['supervisor.info']
        if status & FAULT_FLAGS or not all(math.isfinite(v) for v in (*xyz, speed_z, yaw)):
            raise RuntimeError('supervisor fault or invalid state estimate')

        if active:
            violations = []
            horizontal = math.hypot(*xyz[:2])
            ceiling = self.rise_m + .10
            if horizontal > XY_LIMIT_M:
                violations.append(f'Sideways distance {horizontal * 100:.1f} cm exceeds {XY_LIMIT_M * 100:g} cm')
            if not -POSE_TOLERANCE_M <= xyz[2] <= ceiling:
                violations.append(f'Rise {xyz[2] * 100:+.1f} cm is outside {-POSE_TOLERANCE_M * 100:g} to {ceiling * 100:g} cm')
            if abs(yaw) > 30:
                violations.append(f'Heading {yaw:+.1f}° exceeds the ±30° limit')
            if violations:
                raise OnboardLimit(self.phase, state_s, xyz, yaw, violations)
            if not self.gate.service_watchdog():
                raise StopLatched(self.gate.reason)
            self.gate.renew_control_lease()
        elif not self.fresh(self.last_pose_s, .2):
            self.healthy_since = None
        accepted = self.feed(row)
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
            if self.accept_start_request(start, start_allowed):
                self.phase, self.phase_s = ('bench_motor' if bench_motor else 'takeoff'), now
                self.gate.renew_control_lease()
                if not self.gate.service_watchdog():
                    raise StopLatched(self.gate.reason)
                if self.onboard_liftoff is None:
                    self.gate.send_control(lambda: self.cf.high_level_commander.takeoff(self.rise_m, self.ascent_s))
                else:
                    self.gate.send_control(lambda: self.onboard_liftoff.request(
                        self.rise_m, self.ascent_s, self.pose[2]))
                self.takeoff_host_s = now
            return
        self.flying_seen |= bool(status & IN_FLIGHT)
        elapsed = now - self.phase_s
        if self.phase in ('takeoff', 'bench_motor') and self.onboard_liftoff is not None:
            self.onboard_liftoff.check_response(elapsed)
            if self.phase == 'takeoff':
                self.onboard_liftoff.require_clearance(elapsed)
        if self.phase == 'bench_motor' and elapsed >= 6:
            raise TimeoutError('bench motor command reached its time limit')
        if self.phase == 'takeoff' and elapsed >= self.ascent_s:
            if self.height_settled(row, accepted, xyz[2], speed_z, status):
                self.phase, self.phase_s = 'hold', now
                self.hover_entry_host_s = now
            elif elapsed >= self.ascent_s + .8:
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


class OnboardLiftoff:
    """One takeoff request to firmware that owns the thrust limit and handoff."""

    API_PARAM = 'hlCommander.liftPulseApi'
    API_VERSION = '10'
    LIMIT_PARAM = 'hlCommander.liftLimitMs'
    COMMAND = 0x70
    FRAME_COMMAND = 0x71

    def __init__(self, cf, clock=time.monotonic):
        available = cf.param.toc.get_element_by_complete_name
        if available(self.API_PARAM) is None or cf.param.get_value(self.API_PARAM) != self.API_VERSION:
            raise RuntimeError(f'onboard liftoff requires firmware with {self.API_PARAM}={self.API_VERSION}')
        if available(self.LIMIT_PARAM) is None:
            raise RuntimeError('the firmware does not report its onboard liftoff limit')
        reported_limit = cf.param.get_value(self.LIMIT_PARAM)
        if reported_limit != str(LIFTOFF_PULSE_LIMIT_MS):
            raise RuntimeError(f'firmware reports a {reported_limit} ms liftoff limit. '
                               f'This runner requires {LIFTOFF_PULSE_LIMIT_MS} ms.')
        from cflib.crtp.crtpstack import CRTPPacket, CRTPPort

        self.cf = cf
        self.packet_type, self.port = CRTPPacket, CRTPPort.SETPOINT_HL
        self.request_id = bytes([self.COMMAND]) + os.urandom(2)
        self.nonce = int.from_bytes(self.request_id[1:], 'little')
        self.clock = clock
        self.response = None
        self.request_s = self.ack_s = None
        self.terminal = None
        self.camera_launch_height_m = None
        self.final_comparison = None
        self.seen_comparisons = set()
        self.last_frame_index = -1
        self.frame_digests = set()
        self.listening = False

    def request(self, rise_m, ascent_s, camera_height_m):
        if self.listening:
            raise RuntimeError('onboard liftoff was already requested')
        self.cf.add_port_callback(self.port, self.on_response)
        self.listening = True
        packet = self.packet_type()
        packet.port = self.port
        packet.channel = 0
        packet.data = self.request_id + struct.pack('<fff', rise_m, ascent_s, camera_height_m)
        self.camera_launch_height_m = struct.unpack_from('<f', packet.data, 11)[0]
        self.request_s = self.clock()
        self.cf.send_packet(packet)

    def offer_frame(self, row, point, now):
        ack_s = self.ack_s
        received = row['host_payload_received_s']
        if (ack_s is None or not ack_s < received <= now
                or now - received >= LIFTOFF_FRAME_MAX_AGE_US / 1_000_000
                or (self.terminal is not None and self.terminal['outcome'] != 'clearance_confirmed')):
            return False
        index = row['capture_index']
        digest = row.get('jpeg_sha256')
        if not self.last_frame_index < index < LIFTOFF_TIME_UNSET or (digest and digest in self.frame_digests):
            return False
        self.last_frame_index = index
        if digest:
            self.frame_digests.add(digest)
        packet = self.packet_type()
        packet.port = self.port
        packet.channel = 0
        # None identifies an explicitly unusable fresh camera observation.
        packet.data = bytes([self.FRAME_COMMAND]) + self.request_id[1:] + struct.pack(
            '<IIfff', index, int((received - ack_s) * 1_000_000), *(point if point is not None else (math.nan,) * 3))
        self.cf.send_packet(packet)
        return True

    def on_response(self, packet):
        if packet.channel == 0 and len(packet.data) == 4 and packet.data[:3] == self.request_id:
            if packet.data[3] == 0 and self.ack_s is None:
                self.ack_s = self.clock()
            self.response = packet.data[3]

    def on_status(self, stamp, data, _config=None):
        request_id, result, start_us, end_us, clear_us = (data[field] for field in LIFTOFF_REPORT_FIELDS)
        received_s = self.clock()
        if (self.request_s is None or request_id != self.nonce
                or result not in LIFTOFF_TERMINAL or self.terminal is not None or end_us == LIFTOFF_TIME_UNSET):
            return
        if start_us != LIFTOFF_TIME_UNSET and not start_us <= end_us:
            return
        if clear_us != LIFTOFF_TIME_UNSET and not (start_us < clear_us <= end_us
                                                   and clear_us < LIFTOFF_PULSE_LIMIT_US):
            return
        if result == 2 and (clear_us == LIFTOFF_TIME_UNSET
                            or end_us > LIFTOFF_PULSE_LIMIT_US + LIFTOFF_CUTOFF_TELEMETRY_TOLERANCE_US):
            return
        self.terminal = dict(outcome=LIFTOFF_TERMINAL[result], telemetry_received_host_s=received_s,
                             telemetry_onboard_ms=stamp, acceptance_elapsed_us=0,
                             boost_start_elapsed_us=None if start_us == LIFTOFF_TIME_UNSET else start_us,
                             boost_end_elapsed_us=end_us,
                             clearance_elapsed_us=None if clear_us == LIFTOFF_TIME_UNSET else clear_us)

    def on_comparison(self, stamp, data):
        received_s = self.clock()
        begin, request_id, index, compared_us, age_us, camera_rise, onboard_rise, end = (
            data[field] for field in LIFTOFF_COMPARISON_FIELDS)
        key = (index, compared_us)
        if (self.request_s is None or request_id != self.nonce or begin != end or index == LIFTOFF_TIME_UNSET
                or not 0 <= age_us <= compared_us < LIFTOFF_PULSE_LIMIT_US
                or age_us >= LIFTOFF_FRAME_MAX_AGE_US
                or not all(math.isfinite(rise) for rise in (camera_rise, onboard_rise))
                or key in self.seen_comparisons):
            return
        self.seen_comparisons.add(key)
        sample = dict(request_id=request_id, revision=begin, frame_index=index,
                      compared_elapsed_us=compared_us, receipt_age_upper_bound_us=age_us,
                      matched_elapsed_us=compared_us - age_us, camera_rise_m=camera_rise,
                      onboard_rise_m=onboard_rise, telemetry_received_host_s=received_s, telemetry_onboard_ms=stamp)
        if self.final_comparison is None or compared_us > self.final_comparison['compared_elapsed_us']:
            self.final_comparison = sample
        return sample

    def disagreement_comparison_observed(self):
        return (self.final_comparison is not None
                and self.final_comparison['compared_elapsed_us'] == self.terminal['boost_end_elapsed_us'])

    def require_clearance(self, elapsed):
        terminal = self.terminal
        if terminal is None:
            if elapsed >= LIFTOFF_STATUS_TIMEOUT_S:
                raise RuntimeError('the firmware did not report a liftoff outcome')
        elif terminal['outcome'] != 'clearance_confirmed':
            raise RuntimeError(f"onboard liftoff aborted ({terminal['outcome']})")

    def summary(self, hover_entry_host_s):
        terminal = self.terminal
        report = dict(firmware_api=int(self.API_VERSION), boost_limit_ms=LIFTOFF_PULSE_LIMIT_MS,
                      firmware_limit_verified=True,
                      request_host_s=self.request_s,
                      acknowledged_host_s=self.ack_s,
                      camera_launch_height_m=self.camera_launch_height_m,
                      final_comparison=self.final_comparison,
                      hover_entry_host_s=hover_entry_host_s, **(terminal or {}))
        if terminal is not None and terminal['outcome'] == 'height_disagreement':
            report['final_comparison_is_disagreement_decision'] = self.disagreement_comparison_observed()
        if terminal is None or terminal['outcome'] != 'clearance_confirmed':
            return report
        report['boost_to_clearance_s'] = (terminal['clearance_elapsed_us'] -
                                          terminal['boost_start_elapsed_us']) / 1_000_000
        report['clearance_to_boost_end_s'] = (terminal['boost_end_elapsed_us'] -
                                               terminal['clearance_elapsed_us']) / 1_000_000
        if hover_entry_host_s is not None and self.ack_s is not None:
            offset_s = terminal['boost_end_elapsed_us'] / 1_000_000
            latest_handoff = min(self.ack_s + offset_s, terminal['telemetry_received_host_s'])
            earliest_handoff = self.request_s + offset_s
            report['handoff_to_hover_host_bounds_s'] = [hover_entry_host_s - latest_handoff,
                                                        hover_entry_host_s - earliest_handoff]
        return report

    def check_response(self, elapsed):
        response = self.response
        if response is None and elapsed >= .3:
            raise RuntimeError('the firmware did not acknowledge onboard liftoff')
        if response is not None and response != 0:
            raise RuntimeError(f'the firmware rejected onboard liftoff (status {response})')

    def close(self):
        if self.listening:
            self.cf.remove_port_callback(self.port, self.on_response)


@contextmanager
def telemetry(cf, *, bench_samples=None, axes_diagnostics=False, lift_samples=None, trace=None,
              onboard_liftoff=None):
    from cflib.crazyflie.log import LogConfig

    state_names = ('stateEstimate.x', 'stateEstimate.y', 'stateEstimate.z', 'stateEstimate.vz',
                   'stabilizer.yaw', 'supervisor.info', 'locSrvZ.tick')
    variance_names = ('kalman.varPX', 'kalman.varPY', 'kalman.varPZ')
    position_variances = ()
    if trace is not None:
        available = cf.log.toc.get_element_by_complete_name
        position_variances = tuple(field for field in ('kalman.varX', 'kalman.varY', 'kalman.varZ')
                                   if available(field) is not None)
    values = dict(state=(None, {}), variance=(None, ()), motors=(None, ()), input_s=None, tick=None)
    values['liftoff'] = deque(maxlen=LIFTOFF_TRACE_SAMPLES)
    if axes_diagnostics:
        available = cf.log.toc.get_element_by_complete_name
        diagnostic_names = tuple(name for name in ('stabilizer.rtStab', 'kalman.rtUpdate',
                                                    'kalman.stateX', 'kalman.stateY', 'kalman.stateZ') if available(name))
    else:
        diagnostic_names = ()
    values['axes_startup'] = (None, {})
    values['reports_stabilizer_rate'] = 'stabilizer.rtStab' in diagnostic_names

    def on_state(stamp, data, config):
        now = time.monotonic()
        if data['locSrvZ.tick'] != values['tick']:
            if values['tick'] is not None:
                values['input_s'] = now
            values['tick'] = data['locSrvZ.tick']
        values['state'] = now, data
        if trace is not None:
            trace.record('state', now, onboard_ms=stamp, **data)
        if bench_samples is not None:
            bench_samples.append(dict(host_s=now, onboard_ms=stamp, **data))

    def on_variance(stamp, data, config):
        now = time.monotonic()
        values['variance'] = now, tuple(data[name] for name in variance_names)
        if trace is not None:
            trace.record('variance', now, onboard_ms=stamp, **data)

    def on_motors(stamp, data, config):
        now = time.monotonic()
        if bench_samples is not None:
            values['motors'] = now, tuple(data[name] for name in MOTOR_FIELDS)
            bench_samples.append(dict(host_s=now, onboard_ms=stamp, **data))
        if lift_samples is not None:
            lift_samples.append(dict(host_s=now, onboard_ms=stamp, **data))
        if trace is not None:
            trace.record('lift', now, onboard_ms=stamp, **data)

    def on_diagnostics(stamp, data, config):
        now = time.monotonic()
        values['axes_startup'] = now, data
        if bench_samples is not None:
            bench_samples.append(dict(host_s=now, onboard_ms=stamp, **data))

    def on_comparison(stamp, data, _config):
        sample = onboard_liftoff.on_comparison(stamp, data)
        if sample is not None and trace is not None:
            trace.record('liftoff_comparison', sample['telemetry_received_host_s'], **sample)

    configs = []
    try:
        blocks = [('ArUco demo state', 50, state_names, on_state),
                  ('ArUco demo variance', 100, variance_names + position_variances, on_variance)]
        if onboard_liftoff is not None:
            blocks.append(('ArUco liftoff outcome', 20, LIFTOFF_REPORT_FIELDS, onboard_liftoff.on_status))
            blocks.append(('ArUco height comparison', LIFTOFF_COMPARISON_PERIOD_MS,
                           LIFTOFF_COMPARISON_FIELDS, on_comparison))
        if lift_samples is not None:
            blocks.append(('ArUco lift diagnostics', LIFT_PERIOD_MS, LIFT_FIELDS, on_motors))
        elif bench_samples is not None:
            blocks.append(('ArUco bench PWM', 50, MOTOR_FIELDS, on_motors))
        if diagnostic_names:
            blocks.append(('ArUco estimator diagnostics', 100, diagnostic_names, on_diagnostics))
        for name, period, data, callback in blocks:
            config = LogConfig(name, period)
            for field in data:
                config.add_variable(field)
            config.data_received_cb.add_callback(callback)
            if data == LIFT_FIELDS and bench_samples is None:
                config.error_cb.add_callback(lambda unused, error: values.update(lift_error=error))
            else:
                config.error_cb.add_callback(lambda unused, error: values.update(error=error))
            cf.log.add_config(config)
            configs.append(config)
            config.start()
        if trace is not None:
            trace.blocks.update(state=dict(period_ms=50, fields=state_names),
                                variance=dict(period_ms=100, fields=variance_names),
                                lift=dict(period_ms=LIFT_PERIOD_MS, fields=LIFT_FIELDS))
            if onboard_liftoff is not None:
                trace.blocks['liftoff_comparison'] = dict(period_ms=LIFTOFF_COMPARISON_PERIOD_MS,
                                                          fields=LIFTOFF_COMPARISON_FIELDS)

            def on_optional(kind, stamp, data, config):
                now = time.monotonic()
                if kind == 'liftoff':
                    values['liftoff'].append((now, stamp, data[LIFTOFF_FIELD]))
                trace.record(kind, now, onboard_ms=stamp, **data)

            def on_optional_error(kind, config, error):
                trace.errors[kind] = str(error)

            for kind, period, fields in trace.configure(cf.log.toc.toc, cf.param.values):
                try:
                    config = LogConfig(f'ArUco {kind}', period)
                    for field in fields:
                        config.add_variable(field)
                    config.data_received_cb.add_callback(partial(on_optional, kind))
                    config.error_cb.add_callback(partial(on_optional_error, kind))
                    cf.log.add_config(config)
                    configs.append(config)
                    config.start()
                    trace.blocks[kind] = dict(period_ms=period, fields=fields)
                except (AttributeError, KeyError, ValueError, RuntimeError) as error:
                    trace.errors[kind] = str(error)
        yield values
    finally:
        for config in configs:
            config.stop()


def check_link(radio, values):
    if not radio.is_link_open() or values.get('error'):
        raise RuntimeError('radio link or onboard logging failed')


def save_lift_telemetry(output, samples, report, log_error):
    path = output / 'lift_telemetry.csv'
    takeoff = report.get('takeoff_host_s')
    with path.open('x', newline='') as stream:
        writer = csv.DictWriter(stream, ('host_s', 'onboard_ms', 'seconds_from_takeoff', *LIFT_FIELDS))
        writer.writeheader()
        for sample in samples:
            offset = sample['host_s'] - takeoff if takeoff is not None else None
            writer.writerow(dict(sample, seconds_from_takeoff=offset))
    report['lift_telemetry'] = dict(path=path.name, samples=len(samples), requested_period_ms=LIFT_PERIOD_MS)
    if log_error is not None:
        report['lift_telemetry']['logging_error'] = str(log_error)


def wait_for_axis_startup(demo, radio, values, fd, guide, report):
    if not values['reports_stabilizer_rate']:
        return
    if guide is not None:
        guide.cue('LET THE DRONE SETTLE', 'Leave the drone still while it starts measuring its position.',
                  feed='Radio connected  •  Waiting for the drone’s sensors')
    deadline = time.monotonic() + 8
    while time.monotonic() < deadline:
        read_controls(fd, guide)
        check_link(radio, values)
        received, diagnostic = values['axes_startup']
        rate = diagnostic.get('stabilizer.rtStab', 0.)
        if demo.fresh(received, .4) and math.isfinite(rate) and rate > 0:
            report['axes_startup']['stabilizer_rate_hz'] = rate
            return
        time.sleep(.05)
    report['axes_startup']['last_reading'] = values['axes_startup'][1]
    raise TimeoutError('The radio connected, but the drone has not started measuring its position. '
                       'With the propellers off, restart it on a level surface and leave it still as it powers up.')


def run_vertical_sweep(demo, camera, radio, values, fd, report, sample_log, guide=None):
    instruction = 'Lift and lower the level drone smoothly. Choose your own range and keep the tag in view.'
    print(f'SWEEP UP AND DOWN | {instruction}', flush=True)
    began = time.monotonic()
    samples = []
    last_camera_s = last_state_s = -math.inf
    while time.monotonic() - began < VERTICAL_SWEEP_S:
        read_controls(fd, guide)
        check_link(radio, values)
        state_s, state = values['state']
        if state.get('supervisor.info', 0) & (IN_FLIGHT | HIGH_LEVEL_ACTIVE):
            raise RuntimeError('supervisor reported motion during the hand-movement test')
        demo.tick(camera.next(), (state_s, state), values['variance'], values['input_s'])
        current = (demo.fresh(state_s, .2) and demo.fresh(values['input_s'], .25)
                   and demo.fresh(demo.last_pose_s, .2))
        if current and state_s > last_state_s and demo.last_pose_s > last_camera_s:
            camera_z, estimator_z = demo.pose[2], state['stateEstimate.z']
            sample_log.write(json.dumps(dict(camera_host_s=demo.last_pose_s, state_host_s=state_s,
                                            camera_z_m=camera_z, estimator_z_m=estimator_z)) + '\n')
            samples.append((camera_z, estimator_z))
            last_camera_s, last_state_s = demo.last_pose_s, state_s
        if guide is not None:
            feed = (f'Height change: camera {demo.pose[2] * 100:+.0f} cm  •  '
                    f'drone {state["stateEstimate.z"] * 100:+.0f} cm' if current else tracking_status(demo, values))
            guide.cue('SWEEP UP AND DOWN', instruction, feed=feed)
        time.sleep(.02)

    sweep = report['vertical_sweep'] = dict(paired_samples=len(samples))
    if len(samples) < 8:
        raise RuntimeError('Too few matching height readings. Keep the tag in view through the sweep.')
    camera_z, estimator_z = np.asarray(samples).T
    spans = np.diff(np.percentile(samples, [5, 95], axis=0), axis=0)[0]
    sweep.update(camera_span_m=float(spans[0]), estimator_span_m=float(spans[1]))
    if spans[0] <= report['frame']['start_z_span_m']:
        raise RuntimeError('The camera could not distinguish the sweep from its normal variation at START.')
    if spans[1] == 0.:
        raise RuntimeError('The camera saw the drone move, but the drone’s own height reading stayed steady.')
    correlation = float(np.corrcoef(camera_z, estimator_z)[0, 1])
    sweep['height_correlation'] = correlation
    if not correlation > .5:
        raise RuntimeError('The camera and drone height readings did not move together consistently.')
    return True


def observe_bench_stop(demo, camera, radio, values, fd, report, trigger_s, *, uncover=False, guide=None):
    deadline = trigger_s + 1.6
    confirmed_s = None
    while time.monotonic() < deadline:
        read_controls(fd, guide)
        check_link(radio, values)
        state_s, state = values['state']
        motor_s, motors = values['motors']
        locked = (demo.fresh(state_s, .2) and state_s > trigger_s
                  and state['supervisor.info'] & LOCKED)
        zero = demo.fresh(motor_s, .2) and motor_s > trigger_s and not any(motors)
        if locked and zero:
            if confirmed_s is None:
                confirmed_s = max(state_s, motor_s)
                report.update(supervisor_lock_observed=True, zero_motor_pwm_observed=True,
                              stop_observed_after_s=confirmed_s - trigger_s)
                if not uncover:
                    return True
                print('Motor output is zero. UNCOVER the tag to check that the stop stays latched.', flush=True)
                deadline = time.monotonic() + 6
            if guide is not None:
                guide.cue('UNCOVER THE TAG', 'Clear the phone’s view. We’ll check that the motors stay stopped.',
                          number=max(1, math.ceil(deadline - time.monotonic())), color='green',
                          feed='Crazyflie locked  •  Motor output zero')
            row = camera.next()
            if (row and row.get('marker', {}).get('detected') is True
                    and row['host_payload_received_s'] > confirmed_s
                    and min(state_s, motor_s) > confirmed_s):
                report['tag_visible_with_stop_latched'] = True
                return True
        elif confirmed_s is not None:
            return False
        time.sleep(.02)
    return False


def measure_liftoff_pulse(samples, request_s, period_ms):
    """Measure one completed pulse using the adjacent onboard samples around its edges."""
    last_idle = None
    first_active = None
    pulse_samples = []
    for host_s, stamp, flag in tuple(samples):
        if first_active is None:
            if flag == 0:
                last_idle = stamp
            elif flag == 1 and host_s >= request_s and last_idle is not None:
                first_active = stamp
                pulse_samples = [last_idle, stamp]
        else:
            pulse_samples.append(stamp)
            if flag == 0:
                width = (stamp - first_active) & 0xFFFFFF
                gaps = [(later - earlier) & 0xFFFFFF for earlier, later in zip(pulse_samples, pulse_samples[1:])]
                return dict(observed_ms=width, sample_period_ms=period_ms,
                            contiguous=all(gap == period_ms for gap in gaps))
    return None


def run_motor_bench(demo, camera, radio, values, fd, test, report, guide=None):
    cues = dict(manual='Press Q now.', tracking='COVER the tag and keep it covered.',
                watchdog='Withholding watchdog keepalives. Keep the tag visible.',
                liftoff='Motors started. Checking that the firmware stops them on its own.')
    if test == 'liftoff' and (demo.trace is None or 'liftoff' not in demo.trace.blocks):
        raise RuntimeError('the liftoff bench requires onboard pulse telemetry')
    preflight_deadline = time.monotonic() + 30
    ready_shown = False
    last_miss_s = None
    motor_started = False
    try:
        while True:
            start = read_controls(fd, guide)
            check_link(radio, values)
            motor_s, motors = values['motors']
            state_s, state = values['state']
            now = time.monotonic()
            idle = False
            if demo.phase == 'preflight':
                if now >= preflight_deadline:
                    raise TimeoutError('bench preflight expired')
                idle = demo.fresh(motor_s, .2) and not any(motors)
                if test == 'liftoff':
                    samples = values['liftoff']
                    pulse_s, _, flag = samples[-1] if samples else (None, None, None)
                    idle = idle and demo.fresh(pulse_s, .1) and flag == 0
            elif (not motor_started and demo.fresh(state_s, .2) and state_s > demo.phase_s
                  and state['supervisor.info'] & HIGH_LEVEL_ACTIVE
                  and demo.fresh(motor_s, .2) and motor_s > demo.phase_s and all(motors)):
                motor_started = True
                report['motor_pwm_before_cut'] = list(motors)
                print(cues[test], flush=True)
                if guide is not None:
                    action, instruction = {
                        'manual': ('STOP THE MOTORS', 'Click Stop, or press Q in the window or terminal.'),
                        'tracking': ('COVER THE TAG', 'Block the camera’s view from the side until UNCOVER appears.'),
                        'watchdog': ('WATCHDOG CHECK', 'Keep the tag visible while the Crazyflie stops on its own.'),
                        'liftoff': ('CHECKING THE PULSE', 'Keep clear of the motors. The firmware will stop them automatically.'),
                    }[test]
                    guide.cue(action, instruction, color='amber', feed='Motor output detected')
                if test == 'watchdog':
                    trigger_s = time.monotonic()
                    report['cut_trigger'] = 'watchdog_keepalives_withheld'
                    break
            if test == 'liftoff' and demo.phase == 'bench_motor':
                elapsed = now - demo.phase_s
                pulse = measure_liftoff_pulse(values['liftoff'], demo.phase_s,
                                              demo.trace.blocks['liftoff']['period_ms'])
                terminal = demo.onboard_liftoff.terminal
                pulse_finished = terminal is not None and (pulse is not None
                                                            or terminal['outcome'] == 'clearance_confirmed')
                if pulse_finished or elapsed >= LIFTOFF_STATUS_TIMEOUT_S:
                    trigger_s = now
                    report['liftoff_pulse'] = pulse
                    if terminal is None or terminal['outcome'] == 'clearance_confirmed':
                        report['cut_trigger'] = 'pulse_bench_backup_stop'
                        report['cut'] = demo.abort(report['cut_trigger'])
                        demo.trace.record('stop', now, phase='bench_motor', reason=report['cut_trigger'])
                    else:
                        report['cut_trigger'] = 'onboard_liftoff_stop'
                    break
                if terminal is not None or state.get('supervisor.info', 0) & LOCKED:
                    time.sleep(.01)
                    continue
            row = camera.next()
            if row and 'detected' in row.get('marker', {}):
                last_miss_s = None if row['marker']['detected'] else row['host_payload_received_s']
            demo.tick(row, values['state'], values['variance'], values['input_s'], start,
                      bench_motor=True, start_allowed=idle)
            if demo.phase == 'preflight':
                ready = idle and demo.ready_to_start(time.monotonic())
                if ready and not ready_shown:
                    print('Bench ready. Press T once for the short motor test.', flush=True)
                if guide is not None:
                    if demo.start_request_until is not None:
                        action, instruction, color = WAITING_FOR_LAUNCH_FRAME
                    else:
                        action, instruction, color = (
                            ('READY', 'Switch to the terminal and press T once.', 'green') if ready else
                            ('HOLD STILL', 'Leave the drone level on its support while the readings settle.', 'blue'))
                    guide.cue(action, instruction, color=color, feed=tracking_status(demo, values))
                ready_shown = ready
            camera.wait_for_update(fd)
    except (KeyboardCut, TrackingLost) as error:
        trigger_s = time.monotonic()
        report['cut'] = demo.abort(str(error))
        window_requested_stop = guide is not None and guide.stop.exists()
        if guide is not None:
            guide.cue('CHECKING STOP', 'Waiting for the Crazyflie to report that motor output is zero.', color='amber')
        is_manual = test == 'manual' and isinstance(error, KeyboardCut)
        is_cover = (test == 'tracking' and isinstance(error, TrackingLost)
                    and last_miss_s is not None and last_miss_s > demo.last_pose_s
                    and trigger_s - demo.last_pose_s >= demo.timeout_s - .075
                    and demo.fresh(last_miss_s, .2))
        if is_cover:
            report['last_screened_position_age_at_cut_s'] = trigger_s - demo.last_pose_s
        report['cut_trigger'] = 'keyboard' if is_manual else 'tracking_loss' if is_cover else 'unexpected_trigger'
        observed = observe_bench_stop(demo, camera, radio, values, fd, report, trigger_s,
                                      uncover=motor_started and is_cover,
                                      guide=None if window_requested_stop else guide)
        return motor_started and (is_manual or is_cover) and observed

    observed = observe_bench_stop(demo, camera, radio, values, fd, report, trigger_s, guide=guide)
    if test == 'liftoff':
        pulse = report['liftoff_pulse']
        if demo.onboard_liftoff.response != 0:
            report['error'] = 'Liftoff bench: The firmware did not acknowledge the pulse request.'
        elif terminal is None or terminal['outcome'] != 'deadline_expired':
            report['error'] = 'Liftoff bench: The firmware did not report a deadline cutoff.'
        elif (pulse is None or not pulse['contiguous'] or pulse['observed_ms'] > LIFTOFF_PULSE_LIMIT_MS
              or terminal['boost_start_elapsed_us'] is None
              or not LIFTOFF_PULSE_LIMIT_US <= terminal['boost_end_elapsed_us']
              <= LIFTOFF_PULSE_LIMIT_US + LIFTOFF_CUTOFF_TELEMETRY_TOLERANCE_US):
            report['error'] = 'Liftoff bench: The samples did not verify the pulse timing.'
        elif not motor_started or not observed:
            report['error'] = 'Liftoff bench: Motor start or zero output and supervisor lock could not be verified.'
        if report['cut_trigger'] == 'onboard_liftoff_stop':
            if observed:
                demo.phase = 'killed'
            else:
                report['cut'] = demo.abort('onboard liftoff stop could not be verified')
        return 'error' not in report
    if not observed:
        raise RuntimeError('watchdog stop was not confirmed by telemetry')
    demo.phase = 'killed'
    return True


def run_demo(args, output, report, guide=None):
    import cflib.crtp
    from cflib.crazyflie import Crazyflie
    from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

    fd = sys.stdin.fileno()
    if hashlib.sha256(CALIBRATION.read_bytes()).hexdigest() != CALIBRATION_HASH:
        raise RuntimeError('the reviewed iPhone calibration differs')
    camera = LiveCamera(output, args.host, args.marker_mm, 'fast', direct_pose=args.onboard_liftoff)
    camera.cmd.remove('--preview')
    camera.cmd.extend(('--opencv-threads', str(args.opencv_threads)))
    if args.onboard_liftoff:
        camera.cmd.append('--grayscale-decode')
    if args.fly:
        camera.cmd[camera.cmd.index('--seconds') + 1] = '0'
    photo_interval = SAMPLE_INTERVAL_S if args.record_video else BENCH_PHOTO_INTERVAL_S
    if args.record_video or args.bench:
        camera.cmd[camera.cmd.index('--save-frame-every') + 1] = str(photo_interval)
    if guide is not None or args.log_lift:
        camera.cmd.append('--underside-angles')
    if guide is not None:
        camera.cmd.append('--bench-preview')
    bench_samples = [] if args.bench else None
    lift_samples = [] if args.log_lift else None
    trace = LaunchTrace() if args.log_lift else None
    values = {}
    try:
        with keyboard_mode(fd), shutdown_signals():
            if guide is not None:
                guide.check()
                guide.cue('STARTING CAMERA', 'Leave the phone facing up with DroidCam open. Keep the tag visible.')
            camera.start()
            config = collect_start(camera, fd, args.rise_cm / 100, guide,
                                   report.setdefault('start_reference', {}), bench=bool(args.bench),
                                   vertical_sweep=args.bench == 'axes')
            report['frame'] = config
            if guide is not None:
                guide.cue('CONNECTING RADIO', 'Keep the drone still at START while Crazyradio connects.',
                          feed=f'Camera tracked the start position  •  {args.uri}')
            cflib.crtp.init_drivers()
            with SyncCrazyflie(args.uri, cf=Crazyflie(rw_cache=str(output / 'cf_cache'))) as radio:
                cf = radio.cf
                deadline = time.monotonic() + 15
                while not radio.is_params_updated():
                    read_controls(fd, guide)
                    if not radio.is_link_open() or time.monotonic() >= deadline:
                        raise TimeoutError('radio or parameter download timed out')
                    time.sleep(.05)
                if args.bench == 'axes':
                    self_test = 'system.selftestPassed'
                    report['axes_startup'] = {}
                    if cf.param.toc.get_element_by_complete_name(self_test):
                        passed = bool(int(cf.param.get_value(self_test)))
                        report['axes_startup']['self_test_passed'] = passed
                        if not passed:
                            raise RuntimeError('The drone reported a failed startup check. '
                                               'With the propellers off, restart it on a level surface. '
                                               'If it repeats, check the Crazyflie console for the failed check.')
                status = cf.supervisor.read_bitfield()
                if status & (FAULT_FLAGS | IN_FLIGHT | HIGH_LEVEL_ACTIVE):
                    raise RuntimeError('start with an idle Crazyflie without supervisor faults')
                if args.bench != 'axes' and not status & CAN_FLY:
                    raise RuntimeError('the Crazyflie supervisor must be ready for the motor test or flight')
                onboard_liftoff = OnboardLiftoff(cf) if args.onboard_liftoff else None
                if guide is not None:
                    guide.check()
                    guide.cue('SETTING UP ESTIMATOR', 'Keep the drone level and still at START.',
                              feed='Camera ready  •  Crazyradio connected')
                configure_estimator(cf, True, report['parameter_writes'])
                for name in ('kalman.initialX', 'kalman.initialY', 'kalman.initialZ', 'kalman.initialYaw'):
                    if float(cf.param.get_value(name)) != 0:
                        raise RuntimeError(f'{name} must be zero for the launch-relative frame')
                reset_estimator(cf, True, report['parameter_writes'])
                demo = Demo(cf, ExtposBridge(config), args.rise_cm / 100, args.loss_seconds,
                            ascent_s=args.ascent_s, trace=trace, onboard_liftoff=onboard_liftoff)
                try:
                    with telemetry(cf, bench_samples=bench_samples, axes_diagnostics=args.bench == 'axes',
                                   lift_samples=lift_samples, trace=trace, onboard_liftoff=onboard_liftoff) as values:
                        try:
                            if args.bench == 'axes':
                                wait_for_axis_startup(demo, radio, values, fd, guide, report)
                                camera.reset_tail()
                                with (output / 'vertical_sweep.jsonl').open('x') as sweep_log:
                                    report['bench_passed'] = run_vertical_sweep(demo, camera, radio, values, fd,
                                                                                report, sweep_log, guide)
                            elif args.bench:
                                report['bench_passed'] = run_motor_bench(demo, camera, radio, values, fd,
                                                                       args.bench, report, guide)
                            else:
                                run_loop(demo, camera, radio, values, fd, guide)
                        except BaseException as error:
                            stop_host_s = time.monotonic()
                            stop_phase = demo.phase
                            report['cut'] = demo.abort(f'{type(error).__name__}: {error}')
                            report['stop'] = dict(host_s=stop_host_s, phase=stop_phase, camera_xyz_m=demo.pose,
                                                  camera_position_host_s=demo.last_pose_s)
                            if trace is not None:
                                trace.record('stop', stop_host_s, phase=stop_phase, reason=str(error))
                            if isinstance(error, OnboardLimit):
                                report['stop'].update(error.details)
                            deadline = time.monotonic() + .4
                            while radio.is_link_open() and time.monotonic() < deadline:
                                _, state = values['state']
                                if state.get('supervisor.info', 0) & LOCKED:
                                    report['supervisor_lock_observed'] = True
                                    break
                                time.sleep(.02)
                            raise
                        finally:
                            if (onboard_liftoff is not None and onboard_liftoff.terminal is not None
                                    and onboard_liftoff.terminal['outcome'] == 'height_disagreement'):
                                # The outcome and exact operands arrive in separate log packets.
                                # Retry receipt briefly after the existing stop handling.
                                deadline = time.monotonic() + .060
                                while (radio.is_link_open() and time.monotonic() < deadline
                                       and not onboard_liftoff.disagreement_comparison_observed()):
                                    time.sleep(.01)
                except BaseException as error:
                    if demo.phase not in ('killed', 'landed'):
                        report['cut'] = demo.abort(f'{type(error).__name__}: {error}')
                    raise
                finally:
                    if onboard_liftoff is not None:
                        onboard_liftoff.close()
                        report['liftoff'] = onboard_liftoff.summary(demo.hover_entry_host_s)
                    report.update(phase=demo.phase, positions_sent=demo.sent, cut_reason=demo.gate.reason,
                                  takeoff_host_s=demo.takeoff_host_s, hold_completed=demo.held)
    finally:
        try:
            camera.close()
        finally:
            if lift_samples is not None:
                try:
                    save_lift_telemetry(output, lift_samples, report, values.get('lift_error'))
                except OSError as error:
                    report['lift_telemetry'] = dict(error=str(error), samples=len(lift_samples))
                    print(f'Could not save lift telemetry: {error}', file=sys.stderr)
                if values.get('lift_error') is not None:
                    trace.errors['lift'] = str(values['lift_error'])
                try:
                    trace.save(output, report)
                except OSError as error:
                    report['launch_telemetry'] = dict(error=str(error), rows=len(trace.rows))
                    print(f'Could not save launch telemetry: {error}', file=sys.stderr)
            if bench_samples is not None:
                photos = camera.folder / 'samples'
                report['photos'] = dict(interval_s=photo_interval, saved=len(list(photos.glob('*.jpg'))),
                                        folder='camera/samples', frame_log='camera/frames.jsonl')
                with (output / 'bench_telemetry.jsonl').open('x') as log:
                    for sample in tuple(bench_samples):
                        log.write(json.dumps(sample) + '\n')


def run_loop(demo, camera, radio, values, fd, guide=None):
    flight_cues = {
        'takeoff': ('TAKING OFF', 'Waiting for ArUco to confirm a steady height.', 'amber'),
        'hold': ('HOVERING', 'The Crazyflie is holding above the launch spot.', 'green'),
        'land': ('LANDING', 'Wait for the Crazyflie to confirm touchdown.', 'blue'),
        'stopping': ('CONFIRMING LANDING', 'Waiting for the Crazyflie to report that flight has ended.', 'blue'),
    }
    settling = ('HOLD STILL', 'Keep the drone level while the camera and onboard position settle.', 'blue')
    ready_to_fly = ('READY FOR TAKEOFF', 'Press T once in the terminal to take off.', 'green')
    previous, ready_shown = None, False
    waiting_shown = False
    next_cue_s = 0.
    print('Keep this terminal focused. Enter, Space, Esc, Q or Ctrl+C kills the motors.', flush=True)
    while demo.phase != 'landed':
        start = read_controls(fd, guide)
        check_link(radio, values)
        demo.tick(camera.next(), values['state'], values['variance'], values['input_s'], start)
        now = time.monotonic()
        phase_changed = demo.phase != previous
        if phase_changed:
            print(demo.phase.upper(), flush=True)
            if demo.trace is not None:
                demo.trace.record('phase', now, phase=demo.phase)
            previous = demo.phase
        ready = demo.ready_to_start(now)
        waiting = demo.start_request_until is not None
        if ready and not ready_shown:
            print('Estimator is ready. Press T once to take off.', flush=True)
        if guide is not None and demo.phase != 'landed' and (
                phase_changed or ready != ready_shown or waiting != waiting_shown or now >= next_cue_s):
            if demo.phase == 'preflight':
                action, instruction, color = ready_to_fly if ready else settling
                if waiting:
                    action, instruction, color = WAITING_FOR_LAUNCH_FRAME
            else:
                action, instruction, color = flight_cues[demo.phase]
            rise = f'{demo.pose[2] * 100:+.1f} cm' if demo.fresh(demo.last_pose_s, .2) else 'unavailable'
            guide.cue(action, instruction, color=color, feed=tracking_status(demo, values),
                      detail=f'Rise above launch {rise}  •  Target {demo.rise_m * 100:g} cm')
            next_cue_s = now + .2
        ready_shown = ready
        waiting_shown = waiting
        camera.wait_for_update(fd)


def run_simulated_liftoff(rise_m, loss_seconds, *, ascent_s=ASCENT_S, simulator=None):
    """Run the hover state machine with synthetic vertical motion and an in-process commander."""
    sim = SimulatedLiftoff() if simulator is None else simulator
    config = dict(origin_marker_camera_m=[0., 0., .4],
                  camera_to_world_rotation=[[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
                  max_abs_world_position_m=[XY_LIMIT_M, XY_LIMIT_M, rise_m + .10],
                  alignment_confirmed=True, alignment_notes='Synthetic vertical-only pose.')
    demo = Demo(sim, ExtposBridge(config), rise_m, loss_seconds,
                clock=lambda: sim.now, ascent_s=ascent_s)
    outcome = {}
    try:
        for index in range(1000):
            sim.step(index)
            now = sim.now
            status = CAN_FLY | (IN_FLIGHT if sim.height_m > .001 else 0)
            if sim.height_control_active:
                status |= HIGH_LEVEL_ACTIVE
            state = {'stateEstimate.x': 0., 'stateEstimate.y': 0., 'stateEstimate.z': sim.height_m,
                     'stateEstimate.vz': sim.velocity_m_s, 'stabilizer.yaw': 0., 'supervisor.info': status}
            row = dict(capture_index=index, host_payload_received_s=now,
                       pose_quality=dict(position_eligible=True, translation_m=[0., 0., .4 + sim.height_m]))
            demo.tick(row, (now, state), (now, (.001, .001, .001)), now, start=True)
            if demo.phase == 'landed':
                break
        else:
            raise TimeoutError('simulated hover did not finish')
        outcome['status'] = 'simulated' if demo.held else 'simulated_landed_before_hold'
    except (RuntimeError, TimeoutError) as error:
        demo.abort(str(error))
        outcome.update(status='simulation_failed', error=str(error))
    events = dict(sim.events, hover_entry_s=demo.hover_entry_host_s)
    if sim.outcome == 'clearance_confirmed':
        events['boost_to_clearance_s'] = sim.boost_seconds
        if demo.hover_entry_host_s is not None:
            events['handoff_to_hover_s'] = demo.hover_entry_host_s - events['boost_end_s']
    outcome.update(phase=demo.phase, hold_completed=demo.held, peak_rise_cm=sim.peak_m * 100,
                   liftoff=dict(outcome=sim.outcome, **events),
                   max_thrust_fraction=sim.max_thrust_fraction, boost_seconds=sim.boost_seconds,
                   handoff_rise_cm=sim.handoff_rise_cm, sim_pad_delay_ms=sim.pad_delay_ms,
                   sim_boost_limit_ms=sim.boost_limit_ms, sim_frame_delay_ms=sim.frame_delay_ms,
                   sim_drop_frames=sim.drop_frames)
    return outcome


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument('--fly', action='store_true', help='enable interactive flight mode')
    modes.add_argument('--bench', choices=tuple(BENCH_TITLES),
                       help='run one propellers-off check')
    modes.add_argument('--simulate-direct-liftoff', action='store_true',
                       help='simulate a full-thrust liftoff and height-control handoff without a camera or radio')
    parser.add_argument('--sim-pad-delay-ms', type=int,
                        help='hold the model at its starting height during this opening part of the boost')
    parser.add_argument('--sim-boost-limit-ms', type=int,
                        help='set the simulated thrust cutoff independently of the lift threshold')
    parser.add_argument('--sim-frame-delay-ms', type=int, help='delay simulated ArUco observations during boost')
    parser.add_argument('--sim-drop-frames', action='store_true', help='drop all simulated ArUco observations during boost')
    parser.add_argument('--props-off', action='store_true', help='confirm all four propellers are removed')
    parser.add_argument('--no-cue-window', action='store_true', help='show bench instructions in the terminal only')
    parser.add_argument('--record-video', action='store_true', help='save a timestamped camera video in the session folder')
    parser.add_argument('--log-lift', action='store_true', help='log detailed onboard and ArUco launch diagnostics')
    parser.add_argument('--uri', default=DEFAULT_RADIO_URI, help='Crazyradio URI (default: %(default)s)')
    parser.add_argument('--host', default='172.20.10.1')
    parser.add_argument('--marker-mm', type=float, help='measured black-square side in mm (required outside simulation)')
    parser.add_argument('--opencv-threads', type=int,
                        help='camera worker count (default: 3 for onboard liftoff, 2 otherwise)')
    parser.add_argument('--rise-cm', type=float, help='chosen rise above the launch surface')
    parser.add_argument('--faster-ascent', action='store_true',
                        help=f'request the same rise over {FASTER_ASCENT_S:g} s instead of {ASCENT_S:g} s')
    parser.add_argument('--onboard-liftoff', action='store_true',
                        help='request the bounded thrust pulse from compatible firmware in --fly mode')
    parser.add_argument('--loss-seconds', type=float, default=.5, help='tracking-loss cutoff in seconds')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args(argv)
    for option, value, minimum in (('--sim-pad-delay-ms', args.sim_pad_delay_ms, 0),
                                   ('--sim-boost-limit-ms', args.sim_boost_limit_ms, SimulatedLiftoff.STEP_MS),
                                   ('--sim-frame-delay-ms', args.sim_frame_delay_ms, 0)):
        if value is None:
            continue
        if not args.simulate_direct_liftoff:
            parser.error(f'{option} requires --simulate-direct-liftoff')
        if not minimum <= value <= SimulatedLiftoff.MAX_TIMING_MS or value % SimulatedLiftoff.STEP_MS:
            parser.error(f'{option} must be between {minimum} and {SimulatedLiftoff.MAX_TIMING_MS} ms '
                         f'in {SimulatedLiftoff.STEP_MS} ms increments')
    if bool(args.bench) != args.props_off:
        parser.error('use --bench together with --props-off')
    if args.sim_drop_frames and not args.simulate_direct_liftoff:
        parser.error('--sim-drop-frames requires --simulate-direct-liftoff')
    if args.onboard_liftoff and not args.fly:
        parser.error('--onboard-liftoff requires --fly and compatible firmware')
    if args.bench == 'liftoff':
        args.onboard_liftoff = True
        args.log_lift = True
    if args.opencv_threads is None:
        args.opencv_threads = 3 if args.onboard_liftoff else 2
    if args.opencv_threads < 1:
        parser.error('--opencv-threads must be positive')
    if args.bench and args.rise_cm is None:
        args.rise_cm = 8.
    if args.marker_mm is None and not args.simulate_direct_liftoff:
        parser.error('--marker-mm is required outside simulation')
    if args.marker_mm is not None and (not math.isfinite(args.marker_mm) or args.marker_mm <= 0):
        parser.error('marker size must be positive')
    if args.simulate_direct_liftoff and (args.record_video or args.log_lift):
        parser.error('camera video and aircraft telemetry require a camera or radio session')
    if args.rise_cm is None or not 8 <= args.rise_cm <= MAX_RISE_CM:
        parser.error(f'rise must be between 8 and {MAX_RISE_CM} cm for this low demo')
    if not .2 <= args.loss_seconds <= .8:
        parser.error('loss timeout must be between 0.2 and 0.8 seconds')
    if (args.fly or args.bench) and (not sys.stdin.isatty() or not args.uri.startswith('radio://')):
        parser.error('hardware modes require an interactive terminal and a radio:// URI')
    args.ascent_s = FASTER_ASCENT_S if args.faster_ascent else ASCENT_S
    return args


def main():
    args = parse_args()
    stamp = datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    session = f'aruco-props-off-{args.bench}' if args.bench else 'aruco-hover'
    if args.simulate_direct_liftoff:
        session = 'aruco-simulated-liftoff'
    output = safe_new_directory(args.output or ROOT / 'data' / f'{session}-{stamp}')
    report = dict(status='planned', rise_cm=args.rise_cm, ascent_seconds=args.ascent_s,
                  loss_seconds=args.loss_seconds, record_video=args.record_video,
                  log_lift=args.log_lift, onboard_liftoff=args.onboard_liftoff, parameter_writes=[],
                  opencv_threads_requested=args.opencv_threads,
                  source_exposure_time_known=False,
                  supervisor_lock_observed=False)
    guide = HoverGuide(output, args.bench) if (args.bench or args.fly) and not args.no_cue_window else None
    if args.simulate_direct_liftoff:
        model = SimulatedLiftoff(pad_delay_ms=args.sim_pad_delay_ms or 0,
                                 boost_limit_ms=args.sim_boost_limit_ms or SimulatedLiftoff.DEFAULT_BOOST_LIMIT_MS,
                                 frame_delay_ms=args.sim_frame_delay_ms or 0, drop_frames=args.sim_drop_frames)
        report = dict(rise_cm=args.rise_cm, ascent_seconds=args.ascent_s,
                      **run_simulated_liftoff(args.rise_cm / 100, args.loss_seconds, ascent_s=args.ascent_s,
                                             simulator=model))
    elif args.fly or args.bench:
        try:
            report['radio_uri'] = args.uri
            print(f'Crazyradio target {args.uri}')
            if args.bench != 'axes':
                print(f'Takeoff request is {args.rise_cm:g} cm above launch over {args.ascent_s:g} seconds.')
            if args.onboard_liftoff:
                print(f'Onboard liftoff requested with a {LIFTOFF_PULSE_LIMIT_MS} ms maximum boost. '
                      f'This mode requires firmware API {OnboardLiftoff.API_VERSION}.')
                if args.fly:
                    print('Complete the props-off cutoff check first. Have an experienced adult supervise '
                          'powered validation in a protected test area.')
            print('Use a level, stable launch surface with the underside tag visible from the upward-facing phone.')
            print('Center the tag under the body, printed top toward the nose. Keep the flight area clear.')
            if args.bench:
                report.update(bench=args.bench, bench_passed=False)
                print('Remove all four propellers with power disconnected. Keep them off throughout the test.')
                confirmation = 'props removed'
            else:
                print('A tracking-loss or keyboard kill cuts motor power. Normal completion lands first.')
                confirmation = 'ready'
            if guide is not None:
                if args.bench:
                    guide.cue('SET UP THE BENCH',
                              'Remove all four propellers. Point the phone up at the tag. Type “props removed” in the terminal.',
                              feed=f'Crazyradio target {args.uri}')
                else:
                    guide.cue('SET UP FOR HOVER',
                              'Keep the full tag visible. Type “ready” in the terminal to start preflight.',
                              feed=f'Target rise {args.rise_cm:g} cm over {args.ascent_s:g} s  •  Position feed off')
                try:
                    guide.start()
                except RuntimeError as error:
                    raise RuntimeError(f'{error} Use --no-cue-window for terminal-only mode.') from error
            prompt = f'Type {confirmation} to continue, or anything else to cancel: '
            if guide is not None:
                print(prompt, end='', flush=True)
                while not select.select([sys.stdin], [], [], .1)[0]:
                    guide.check()
                guide.check()
                prompt = ''
            if input(prompt).strip().lower() != confirmation:
                raise KeyboardInterrupt
            run_demo(args, output, report, guide)
            if args.bench:
                report['status'] = 'bench_passed' if report['bench_passed'] else 'bench_failed'
            else:
                report['status'] = 'completed' if report['hold_completed'] else 'landed_before_hold'
        except (KeyboardInterrupt, ShutdownRequested):
            report['status'] = 'operator_stopped'
        except Exception as error:
            report.update(status='failed', error=f'{type(error).__name__}: {error}')
            print(report['error'], file=sys.stderr)
        if args.record_video and (output / 'camera' / 'frames.jsonl').exists():
            try:
                print('Exporting the phone video…', flush=True)
                report['video'] = export_hover_video(output / 'camera', takeoff_host_s=report.get('takeoff_host_s'),
                                                     stop_host_s=report.get('stop', {}).get('host_s'))
                print(f"Video saved: {output / report['video']['path']}")
            except KeyboardInterrupt:
                report['video_error'] = 'Video export cancelled.'
            except (OSError, ValueError, subprocess.SubprocessError) as error:
                report['video_error'] = (getattr(error, 'stderr', None) or str(error)).strip()
                print('Video export failed. The saved camera frames are still available.', file=sys.stderr)
    write_json(output / 'summary.json', report)
    if guide is not None:
        try:
            if args.bench:
                guide.finish_bench(report)
            else:
                guide.finish_flight(report)
        finally:
            guide.close()
    print(f"Demo {report['status']}: {output}")
    return 0 if report['status'] in ('planned', 'completed', 'bench_passed', 'simulated') else 1


if __name__ == '__main__':
    raise SystemExit(main())
