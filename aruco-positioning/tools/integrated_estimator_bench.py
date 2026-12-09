"""USER-RUN camera/radio estimator integration; no arming or movement commands.

Defaults to plan-only. Radio operation needs --bench-radio, a URI, a declared
propulsion-disabled arrangement and interactive confirmations. Camera runs in
system Python; this runner uses the existing cflib host Python environment.
"""
import argparse
from contextlib import ExitStack
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import threading
import time

from distance_test import ROOT, CALIBRATION, CALIBRATION_HASH, command
from external_position_bench import tail_new_rows
from follower_bench import BenchFollower, PositionFeed
from webcam_bench.bench_alignment import (fit_diagnostic_frame, stable_center, norm, subtract,
                                         diagnostic_axes, DirectionAlignmentError)
from webcam_bench.bench_cues import StageGuide
from webcam_bench.extpos_bridge import CameraRelativeBridge, ExtposBridge, deliver_diagnostic, vector
from webcam_bench.files import safe_new_directory
from webcam_bench.latest import open_pose_pipe, take_latest_pose


def ready(label, guide=None, instruction='', force_manual=False):
    if guide:
        guide.show('SETUP' if force_manual else 'NEXT TEST', instruction or label, stage=label, color='amber')
    if guide is None or not guide.automatic or force_manual:
        while True:
            answer = input(f'{label}: type ready, or q to stop: ').strip().lower()
            if answer in ('q', 'quit'):
                raise KeyboardInterrupt
            if answer == 'ready':
                break
    if guide:
        guide.countdown(label, instruction)
    else:
        for remaining in range(5, 0, -1):
            print(f'{label} starts in {remaining}...', flush=True)
            time.sleep(1)


def confirm_safety(mode):
    if mode == 'props-removed':
        arrangement = 'All FOUR propellers physically removed.'
    elif mode == 'mixed-two-two':
        arrangement = ('Exactly TWO motors electrically unplugged, with their propellers still attached; '
                       'the OTHER TWO motors have their propellers removed. '
                       'Every motor with a propeller is electrically disconnected.')
    else:
        raise ValueError('Explicit supported propulsion-disabled arrangement required.')
    print(arrangement)
    print('Check this with drone power disconnected. Keep this arrangement throughout the bench. Close cfclient and other flight/control clients.')
    if input('Type disabled to confirm this exact setup, or anything else to cancel: ').strip().lower() != 'disabled':
        raise KeyboardInterrupt
    return arrangement


def fresh_position(row, now):
    received = row.get('host_payload_received_s')
    quality = row.get('pose_quality') or {}
    if not isinstance(received, (int, float)) or not math.isfinite(received) or not 0 <= now-received <= .2:
        return None
    if quality.get('position_eligible') is not True:
        return None
    try:
        return vector(quality.get('translation_m'))
    except ValueError:
        return None


class LiveCamera:
    def __init__(self, output, host, marker_mm=80, corner_mode='scale-aware-v2', *, direct_pose=False):
        self.folder = output/'camera'
        self.frames = self.folder/'frames.jsonl'
        self.cmd = command(self.folder, host)+['--corner-mode', corner_mode]
        self.cmd[0] = '/usr/bin/python3'
        self.cmd[self.cmd.index('--marker-mm')+1] = str(marker_mm)
        self.cmd[self.cmd.index('--seconds')+1] = '900'
        self.cmd[self.cmd.index('--save-frame-every')+1] = '5'
        self.process = self.stream = self.transcript = None
        self.direct_pose = direct_pose
        self.pose_fd = None

    def start(self):
        self.transcript = (self.folder.parent/'camera_console.log').open('x')
        with ExitStack() as stack:
            cmd, fds = self.cmd, ()
            if self.direct_pose:
                self.pose_fd, writer = open_pose_pipe()
                stack.callback(os.close, writer)
                fds = (self.pose_fd, writer)
                cmd = [*cmd, '--pose-feed-fds', *map(str, fds)]
            self.process = subprocess.Popen(cmd, cwd=ROOT, stdout=self.transcript,
                                            stderr=subprocess.STDOUT, start_new_session=True, pass_fds=fds)
        deadline = time.monotonic()+20
        while not self.frames.exists():
            self.check()
            if time.monotonic() > deadline:
                raise TimeoutError('Camera log not created within 20 s; inspect camera_console.log.')
            time.sleep(.05)
        if not self.direct_pose:
            self.stream = self.frames.open('rb')
        self.reset_tail()

    def check(self):
        if self.process is None or self.process.poll() is not None:
            raise RuntimeError('Camera stopped; inspect camera_console.log. No further positions sent.')

    def reset_tail(self):
        if self.pose_fd is not None:
            take_latest_pose(self.pose_fd)
            return
        self.stream.seek(0, 2)
        self.rows = tail_new_rows(self.stream)

    def next(self):
        self.check()
        if self.pose_fd is not None:
            return take_latest_pose(self.pose_fd)
        return next(self.rows)

    def wait_for_update(self, input_fd, timeout=.01):
        if self.pose_fd is None:
            time.sleep(timeout)
        else:
            select.select([input_fd, self.pose_fd], [], [], timeout)

    def close(self):
        if self.stream:
            self.stream.close()
        if self.process is not None and self.process.poll() is None:
            self.process.send_signal(signal.SIGINT)
            try:
                self.process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                self.process.terminate()
                try:
                    self.process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    self.process.kill()
                    self.process.wait(timeout=3)
        if self.transcript:
            self.transcript.close()
        if self.pose_fd is not None:
            os.close(self.pose_fd)
            self.pose_fd = None


class AlignmentNotStable(TimeoutError):
    """An endpoint did not settle; retry this stage without reconnecting."""


def collect_center(camera, check_radio, audit=None, label='alignment', guide=None, start_origin=None):
    camera.reset_tail()  # Discard all frames that arrived during prompts/countdown.
    deadline = time.monotonic()+12
    samples, previous_time, previous_index = [], None, None
    last_notice = -math.inf
    while time.monotonic() < deadline:
        check_radio()
        row = camera.next()
        if row is None:
            time.sleep(.02)
            continue
        now = time.monotonic()
        point = fresh_position(row, now)
        too_close = point is not None and start_origin is not None and norm(subtract(point, start_origin)) < .08
        if too_close:
            # Do not sample START as a direction endpoint while the user begins moving.
            point = None
        received, index = row.get('host_payload_received_s'), row.get('capture_index')
        if (point is None or not isinstance(index, int) or index < 0 or
                (previous_time is not None and not 0 < received-previous_time <= .25) or
                (previous_index is not None and index <= previous_index)):
            samples, previous_time, previous_index = [], None, None
            if now-last_notice > 1:
                print('Move away from START in the requested direction, then hold.' if too_close else
                      'Waiting for fresh accepted XYZ; keep marker close, flat and fully visible.', flush=True)
                if guide:
                    guide.show(**dict(guide.current, feed='FEED OFF - move to endpoint, then hold marker visible'))
                last_notice = now
            continue
        previous_time, previous_index = received, index
        samples.append((received, index, point))
        # Retain a full two-second window, including the oldest boundary sample.
        # Old movement ages out only after enough new consecutive samples arrive.
        while len(samples) > 1 and received-samples[1][0] >= 2:
            samples.pop(0)
        if received-samples[0][0] >= 2 and len(samples) >= 12:
            detail = dict(phase=label, host_checked_s=now,
                          first_capture_index=samples[0][1], last_capture_index=index,
                          first_received_s=samples[0][0], last_received_s=received,
                          span_s=received-samples[0][0])
            try:
                center = stable_center([s[2] for s in samples], diagnostics=detail)
            except ValueError as error:
                detail.update(status='moving_or_variable', reason=str(error))
                center = None
            else:
                detail['status'] = 'accepted'
            if audit is not None:
                audit.write(json.dumps(detail, allow_nan=False)+'\n'); audit.flush()
            if center is not None:
                return center
            if now-last_notice > 1:
                print(f"{label}: waiting for you to settle; window radius "
                      f"{detail['max_radius_model_m']:.3f} model-m, limit 0.030. Hold the endpoint still.", flush=True)
                last_notice = now
                if guide:
                    guide.show(**dict(guide.current, feed='FEED OFF - waiting for the endpoint to settle'))
    raise AlignmentNotStable('No stable two-second accepted-XYZ window in 12 s. No external positions sent; retry this endpoint.')


def sample_alignment_point(camera, check_radio, label, instruction, output, report, guide=None, validate_direction=None):
    retries = 0
    while True:
        report['current_stage'] = 'align_'+label
        print('\n'+instruction+' No external positions sent yet.', flush=True)
        ready('Align '+label, guide, instruction)
        attempt = dict(phase=label, host_started_s=time.monotonic(), status='collecting')
        report.setdefault('alignment_attempts', []).append(attempt)
        try:
            with (output/'alignment_samples.jsonl').open('a') as audit:
                origin = (report.get('alignment_points_camera_m') or {}).get('origin')
                local_start = None
                if label != 'origin' and origin is not None:
                    print('HOLD START: stay at START, level and same heading. Wait for MOVE; sampling your current start first.', flush=True)
                    if guide:
                        guide.show('HOLD START', 'Stay level at START. Do NOT move yet. MOVE will appear after the start sample.',
                                   stage='Baseline for '+label)
                    report['current_stage'] = 'align_'+label+'_start'
                    local_start = collect_center(camera, check_radio, audit=audit, label=label+'_start', guide=guide)
                    attempt['start_center_camera_m'] = local_start
                    attempt['start_offset_model_m'] = norm(subtract(local_start, origin))
                    if attempt['start_offset_model_m'] > .10:
                        raise AlignmentNotStable('Returned START differs by >0.10 model-m from the first START. Return closer and retry.')
                report['current_stage'] = 'align_'+label
                if label == 'origin':
                    print('HOLD NOW: stay level and still at START until the sample is ACCEPTED.', flush=True)
                else:
                    direction = {'up': 'straight UP', 'forward': 'horizontally FORWARD', 'left': 'horizontally LEFT'}[label]
                    print(f'MOVE NOW: move {direction} once, about a hand-span, then STOP and HOLD.', flush=True)
                    print('Keep the same heading and level attitude. Do not return to START until ACCEPTED.', flush=True)
                print('COLLECTING: waiting up to 12 seconds for a stable two-second window.', flush=True)
                if guide:
                    action = 'HOLD STILL' if label == 'origin' else 'MOVE '+label.upper()+' THEN HOLD'
                    guide.show(action, 'Move once, then STOP and HOLD until ACCEPTED. Keep level and the same heading.'
                               if label != 'origin' else 'Stay level and still at START until ACCEPTED.', stage='Align '+label)
                center = collect_center(camera, check_radio, audit=audit, label=label, guide=guide, start_origin=local_start)
                if validate_direction is not None:
                    validate_direction(label, center, local_start)
                if local_start is not None:
                    report.setdefault('alignment_direction_origins_camera_m', {})[label] = local_start
        except (AlignmentNotStable, DirectionAlignmentError) as error:
            attempt.update(status='direction_check_failed' if isinstance(error, DirectionAlignmentError) else 'not_stable', reason=str(error))
            print(str(error), flush=True)
            if guide:
                guide.show('REPEAT '+label.upper(), str(error)+' Return to START for the next countdown.', color='amber')
                guide.hold(3)
        else:
            attempt.update(status='accepted', center_camera_m=center)
            print(f'{label.upper()} ACCEPTED. Follow the next instruction before moving again.', flush=True)
            if guide:
                guide.show(label.upper()+' ACCEPTED', 'Next: return to START during the countdown.',
                           stage='Alignment sample saved', color='green')
                guide.hold(2)
            return center
        finally:
            attempt['host_finished_s'] = time.monotonic()
        if guide and guide.automatic:
            retries += 1
            if retries >= 3:
                raise AlignmentNotStable('Three attempts failed for '+label+'; stopping with no external positions sent. '+attempt['reason'])
            print('Repeating this endpoint automatically after the next countdown; return to START.', flush=True)
            continue
        while True:
            answer = input('Type retry to repeat THIS endpoint (radio/camera stay open), or q to stop: ').strip().lower()
            if answer == 'retry':
                break
            if answer in ('q', 'quit'):
                raise KeyboardInterrupt


def configure_estimator(cf, allow, writes):
    selected = cf.param.get_value('stabilizer.estimator')
    if selected != '2':
        if not allow:
            raise RuntimeError('EKF not selected. Rerun with --configure-ekf to allow estimator-only setup.')
        cf.param.set_value('stabilizer.estimator', '2')
        writes.append(['stabilizer.estimator', '2'])
        deadline = time.monotonic()+5
        while cf.param.get_value('stabilizer.estimator') != '2':
            if time.monotonic() > deadline:
                raise TimeoutError('EKF selection was not confirmed.')
            time.sleep(.05)


def reset_estimator(cf, allow, writes):
    if not allow:
        return
    try:
        cf.param.set_value('kalman.resetEstimation', '1')
        writes.append(['kalman.resetEstimation', '1'])
        time.sleep(.1)
    finally:
        cf.param.set_value('kalman.resetEstimation', '0')
        writes.append(['kalman.resetEstimation', '0'])
    time.sleep(1)


PHASE_CUES = {
    'stationary': [(0, 'HOLD STILL at START, level and at the original heading, until this test ends.')],
    'hand_movement': [
        (0, 'HOLD STILL at START; wait for the next MOVE cue.'),
        (5, 'MOVE slowly UP and BACK to START; keep level and heading fixed.'),
        (10, 'MOVE slowly FORWARD and BACK to START; keep level and heading fixed.'),
        (15, 'MOVE slowly LEFT and BACK to START; keep level and heading fixed.'),
        (20, 'HOLD STILL at START until this test ends.'),
    ],
    'cover_recovery': [
        (0, 'SHOW the marker and HOLD STILL at START.'),
        (5, 'COVER the marker NOW; keep the drone and phone still.'),
        (12, 'UNCOVER the marker NOW; keep it visible and HOLD STILL until this test ends.'),
    ],
}


def feed_phase(camera, bridge, send, state, check_radio, label, seconds, events,
               counts=None, guide=None, follower=None, proposal_log=None):
    import select
    if counts is None:
        counts = dict(positions_sent=0, blocked=0, idle_polls=0)
    camera.reset_tail()
    end, next_status = time.monotonic()+seconds, 0
    last_sent, last_target = None, None
    cue_shown = None
    camera_relative = send is None
    source = 'camera_relative_preview' if camera_relative else 'external_position_send'
    position = PositionFeed(bridge.max_host_age_ms/1000, source) if follower else None
    cues = PHASE_CUES.get(label, [])
    if label == 'latency_sweep':
        cues = [(0, 'SWEEP UP AND DOWN smoothly through the range you choose. Keep the drone level and the tag visible.')]
    if follower:
        counts.update(proposal_rows=0, both_current_rows=0, nonzero_proposal_rows=0,
                      model_status_counts={}, position_status_counts={})
        cues = [
            (0, 'ENTER the AI Deck view. Stay centered with the drone still at START.'),
            (seconds*.33, 'COVER only the ArUco marker. Keep the drone and phone still.'),
            (seconds*.57, 'UNCOVER the marker and return to the AI Deck view.'),
            (seconds*.80, 'STEP OUT of the AI Deck view. Leave the marker visible to the phone.'),
        ]
    if camera_relative:
        counts['positions_logged'] = 0
        cues = [
            (0, 'ENTER the AI Deck view. Keep the drone still and marker visible to the phone.'),
            (seconds*.40, 'MOVE one small step toward the AI Deck camera and hold.'),
            (seconds*.75, 'STEP OUT of the AI Deck view. Leave the drone marker visible.'),
        ]
    while time.monotonic() < end:
        check_radio()
        readable, _, _ = select.select([sys.stdin], [], [], 0)
        if readable and sys.stdin.readline().strip().lower() == 'q':
            raise KeyboardInterrupt
        row = camera.next()
        now = time.monotonic()
        elapsed = seconds-(end-now)
        due = [cue for cue in cues if cue[0] <= elapsed]
        if due and due[-1][0] != cue_shown:
            cue_shown = due[-1][0]
            print(f'\nACTION [{label} t={elapsed:.1f}s]: {due[-1][1]}', flush=True)
            if guide:
                action = ('UNCOVER MARKER' if 'UNCOVER' in due[-1][1] else
                          'COVER MARKER' if 'COVER' in due[-1][1] else
                          'MOVE UP AND BACK' if 'UP and BACK' in due[-1][1] else
                          'MOVE FORWARD AND BACK' if 'FORWARD and BACK' in due[-1][1] else
                          'MOVE LEFT AND BACK' if 'LEFT and BACK' in due[-1][1] else
                          'SWEEP UP AND DOWN' if 'SWEEP UP AND DOWN' in due[-1][1] else
                          'STEP CLOSER' if 'one small step' in due[-1][1] else
                          'STEP OUT' if 'STEP OUT' in due[-1][1] else
                          'ENTER VIEW' if 'ENTER' in due[-1][1] else 'HOLD STILL')
                guide.show(action, due[-1][1], stage=label,
                           color='purple' if action == 'COVER MARKER' else 'green',
                           feed='CAMERA XYZ LOG' if camera_relative else 'DIAGNOSTIC FEED - accepted fresh positions only')
        if row is None:
            counts['idle_polls'] += 1
        else:
            result = bridge.update(row, now)
            # No stale sample is resent, extrapolated or held through a rejection.
            if camera_relative:
                accepted = result['status'] == 'camera_relative_position'
                counts['positions_logged'] += accepted
            else:
                send_started = time.monotonic() if label == 'latency_sweep' else None
                accepted = deliver_diagnostic(result, send)
                if accepted and send_started is not None:
                    result.update(host_send_call_started_s=send_started, host_send_call_finished_s=time.monotonic())
                counts['positions_sent'] += accepted
            if accepted:
                last_sent = now
                last_target = result.get('camera_relative_marker_m', result['world_marker_m'])
            else:
                counts['blocked'] += 1
            events.write(json.dumps(dict(phase=label, host_checked_s=now,
                                         capture_index=row.get('capture_index'), **result), allow_nan=False)+'\n')
            events.flush()
            if position is not None:
                position.observe(row, result, accepted)
        if follower:
            proposal = follower.sample(position)
            proposal_log.write(json.dumps(dict(phase=label, **proposal), allow_nan=False)+'\n')
            proposal_log.flush()
            counts['proposal_rows'] += 1
            counts['both_current_rows'] += proposal['both_current']
            counts['nonzero_proposal_rows'] += bool(proposal['forward_m_s'] or proposal['yaw_deg_s'])
            for field, value in (('model_status_counts', proposal['status']),
                                 ('position_status_counts', proposal['position_status'])):
                counts[field][value] = counts[field].get(value, 0)+1
            if proposal['status'] == 'stopped':
                raise RuntimeError(f"AI Deck proposal stream stopped: {proposal['reason']}")
        if now >= next_status:
            sending = last_sent is not None and now-last_sent <= .25
            if camera_relative:
                print(f"{label} t={elapsed:.1f}s: logged={counts['positions_logged']} blocked={counts['blocked']} "
                      f"camera-relative XYZ={last_target if position.status(now) == 'position_current' else None}", flush=True)
            else:
                print(f"{label} t={elapsed:.1f}s: sent={counts['positions_sent']} blocked={counts['blocked']} "
                      f"feed={'recent packet' if sending else 'NO CURRENT FEED'} "
                      f"aruco={last_target if sending else None} estimate={state.get('latest')}", flush=True)
            next_status = now+1
            status = (f"t={elapsed:.0f}s - camera XYZ logged {counts['positions_logged']}" if camera_relative else
                      f"t={elapsed:.0f}s - {'RECENT PACKET' if sending else 'NO CURRENT FEED'} - sent {counts['positions_sent']}")
            if follower:
                status += f" - model {proposal['status']} - overlap {counts['both_current_rows']}"
                print(f"Model {proposal['status']}: {proposal['reason']}. Both current rows: {counts['both_current_rows']}.", flush=True)
            if guide:
                guide.show(**dict(guide.current, feed=status))
        if row is None:
            time.sleep(.02)
    return counts


def run_camera_relative_session(args, output, report, guide):
    print('Power the propulsion-disabled drone and leave it still at START. Fix the USB-tethered iPhone with DroidCam open.')
    print('Keep the marker facing the phone. Join the AI Deck Wi-Fi with power saving off and close any other stream client.')
    report['current_stage'] = 'camera_start'
    ready('Open phone camera', guide, 'Keep the drone still at START and the marker visible.', force_manual=True)
    camera = LiveCamera(output, args.host, args.marker_mm, args.corner_mode)
    try:
        camera.start()
        origin = sample_alignment_point(camera, guide.check, 'origin',
                                        'HOLD START for the one camera-relative reference sample.',
                                        output, report, guide)
        report['camera_relative_origin_marker_m'] = origin
        ready('Combined camera-relative test', guide, 'Leave the drone still at START. Follow the person movement cues.')
        report['current_stage'] = label = 'combined_camera_relative'
        counts = dict(label=label, positions_sent=0, blocked=0, idle_polls=0,
                      status='in_progress', host_started_s=time.monotonic())
        report['phases'].append(counts)
        try:
            with BenchFollower(output/'follower', args.follower_host, args.follower_interface, args.phase_seconds) as follower, \
                    (output/'events.jsonl').open('x') as events, (output/'combined_proposals.jsonl').open('x') as proposals:
                feed_phase(camera, CameraRelativeBridge(origin), None, {}, guide.check,
                           label, args.phase_seconds, events, counts=counts, guide=guide,
                           follower=follower, proposal_log=proposals)
                if not counts['both_current_rows']:
                    raise RuntimeError('No overlap between current model proposals and camera-relative positions.')
            counts['status'] = 'completed'
        finally:
            counts['host_finished_s'] = time.monotonic()
    finally:
        camera.close()


def run_session(args, output, report):
    # Hardware imports occur only after explicit runtime flags and confirmations.
    report['current_stage'] = 'preflight'
    safety = confirm_safety(args.motor_safety)
    report['propulsion_disabled_confirmation'] = safety
    guide = StageGuide(output, automatic=not args.manual_stages, delay=args.stage_delay,
                       window=not args.no_cue_window)
    try:
        guide.start()
        if args.camera_relative:
            run_camera_relative_session(args, output, report, guide)
        else:
            run_hardware_session(args, output, report, guide)
    except BaseException:
        guide.finish(False)
        raise
    else:
        guide.finish(True)
    finally:
        guide.close()


def run_hardware_session(args, output, report, guide):
    marker_mm = getattr(args, 'marker_mm', 80)
    print(f'Fixed phone, rear main 1x, USB tether on, DroidCam foreground. Show one {marker_mm:g} mm ID 1 tag.')
    if getattr(args, 'latency_log', False):
        print('For an underside tag, point the phone straight up and keep the tag facing down.')
    print('Choose room FORWARD as the drone nose direction. Keep drone level at a close START position.')
    print('You may now power the propulsion-disabled drone at START. Connect Crazyradio; keep cfclient closed.')
    if args.with_follower:
        print('Connect laptop Wi-Fi to the AI Deck AP with power saving off. Keep the phone on USB and close any other AI Deck stream client.')
    print('Nothing moves the drone automatically: all movement is by your hand.')
    print('For alignment, wait for MOVE NOW after each countdown, then STOP and HOLD until ACCEPTED.')
    print('For estimator tests, follow the terminal ACTION cues, not the camera preview clock.')
    print('Optional --configure-ekf permits ONLY stabilizer.estimator=2 and kalman.resetEstimation=1/0.')
    report['current_stage'] = 'radio_log_only'
    ready('Begin session: connect radio and log onboard estimator', guide,
          'Power the propulsion-disabled drone at START. Ready begins the sequence; later stages start automatically.', force_manual=True)
    import cflib.crtp
    from cflib.crazyflie import Crazyflie
    from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
    from cflib.crazyflie.log import LogConfig
    cflib.crtp.init_drivers()
    camera = LiveCamera(output, args.host, getattr(args, 'marker_mm', 80),
                        getattr(args, 'corner_mode', 'scale-aware-v2'))
    try:
        with SyncCrazyflie(args.uri, cf=Crazyflie(rw_cache=str(output/'cf_cache'))) as scf:
            deadline = time.monotonic()+15
            while not scf.is_params_updated():
                if not scf.is_link_open() or time.monotonic() > deadline:
                    raise TimeoutError('Radio disconnected or parameter download timed out.')
                time.sleep(.05)
            cf = scf.cf
            configure_estimator(cf, args.configure_ekf, report['parameter_writes'])
            report['estimator_selected'] = cf.param.get_value('stabilizer.estimator')
            report['initial_parameters'] = {}
            for name in ('kalman.initialX', 'kalman.initialY', 'kalman.initialZ', 'kalman.initialYaw'):
                value = cf.param.get_value(name)
                report['initial_parameters'][name] = value
                if not math.isfinite(float(value)) or abs(float(value)) > 1e-6:
                    raise ValueError(f'{name} is nonzero; cannot assume the diagnostic zero-origin/heading setup.')
            state, errors, lock = {}, [], threading.Lock()
            latency_log = getattr(args, 'latency_log', False)
            cfg = LogConfig('ArUco integration', 50 if latency_log else 100)
            for name in ('stateEstimate.x', 'stateEstimate.y', 'stateEstimate.z'):
                cfg.add_variable(name, 'float')
            # Use the same onboard sample for incoming XYZ and estimated XYZ during timing runs.
            optional = (('locSrv.x', 'locSrv.y', 'locSrv.z') if latency_log else
                        ('stabilizer.roll', 'stabilizer.pitch', 'stabilizer.yaw'))
            for name in optional:
                group, key = name.split('.')
                if key in cf.log.toc.toc.get(group, {}):
                    cfg.add_variable(name, 'float')
            with (output/'estimator.jsonl').open('x') as logfile:
                def on_state(timestamp, data, unused):
                    with lock:
                        if logfile.closed:
                            return
                        now = time.monotonic()
                        state.update(latest=data.copy(), received_s=now)
                        report['estimator_samples'] += 1
                        logfile.write(json.dumps(dict(device_log_timestamp_ms=timestamp,
                                                      host_received_s=now, state=data))+'\n')
                        logfile.flush()
                cfg.data_received_cb.add_callback(on_state)
                cfg.error_cb.add_callback(lambda unused, message: errors.append(str(message)))
                cf.log.add_config(cfg)
                cfg.start()
                def check_radio(require_state=True):
                    guide.check()
                    if not scf.is_link_open() or errors:
                        raise RuntimeError(f'Radio/logging lost: {errors}; external-position feed stopped.')
                    if require_state and time.monotonic()-state.get('received_s', -math.inf) > 1:
                        raise RuntimeError('Onboard state log is stale; external-position feed stopped.')
                    if require_state:
                        vector([state['latest'].get('stateEstimate.'+axis) for axis in ('x', 'y', 'z')])
                try:
                    deadline = time.monotonic()+5
                    while 'latest' not in state:
                        check_radio(False)
                        if time.monotonic() > deadline:
                            raise TimeoutError('No onboard state samples; inspect log configuration.')
                        time.sleep(.05)
                    print('Onboard estimate received:', state['latest'], flush=True)
                    report['current_stage'] = 'camera_start'
                    ready('Start camera within this same integration session', guide,
                          'Stay at START. Camera will open automatically; keep marker facing the fixed phone.')
                    check_radio()
                    camera.start()
                    points = {}
                    def validate_direction(label, center, local_start):
                        starts = report.get('alignment_direction_origins_camera_m', {})
                        if label == 'forward':
                            diagnostic_axes(subtract(points['up'], starts['up']), subtract(center, local_start))
                        elif label == 'left':
                            diagnostic_axes(subtract(points['up'], starts['up']),
                                            subtract(points['forward'], starts['forward']), subtract(center, local_start))
                    instructions = [
                        ('origin', 'At START, keep level and still; nose points chosen FORWARD.'),
                        ('up', 'Return to START during countdown. HOLD START until MOVE appears. Then move straight UP; STOP and HOLD, level and same heading.'),
                        ('forward', 'Return to START during countdown. HOLD START until MOVE appears. Then move FORWARD along the initial nose direction, at the SAME HEIGHT; STOP and HOLD.'),
                        ('left', 'Return to START during countdown. HOLD START until MOVE appears. Then move LEFT relative to initial nose, at the SAME HEIGHT; STOP and HOLD.'),
                    ]
                    for label, instruction in instructions:
                        points[label] = sample_alignment_point(camera, check_radio, label, instruction, output, report, guide, validate_direction)
                        report['alignment_points_camera_m'] = points.copy()
                    report['current_stage'] = 'fit_alignment'
                    profile = fit_diagnostic_frame(**points, direction_origins=report.get('alignment_direction_origins_camera_m'))
                    (output/'alignment_candidate.json').write_text(json.dumps(profile, indent=2)+'\n')
                    print('Observed direction shifts in diagnostic room XYZ:', profile['diagnostic_direction_checks'])
                    print('UP must be +Z, FORWARD +X, LEFT +Y. Confirm actual hand directions and unchanged phone/heading.')
                    report['current_stage'] = 'confirm_alignment'
                    guide.show('CONFIRM ALIGNMENT', 'Feed OFF. Return to the keyboard once: confirm the directions by typing aligned.', color='amber')
                    if input('Type aligned to confirm for this motor-disabled diagnostic only, or anything else to stop: ').strip().lower() != 'aligned':
                        raise KeyboardInterrupt
                    profile.update(alignment_confirmed=True,
                                   alignment_notes='Operator confirmed UP, initial-nose FORWARD and LEFT in this session; manually fitted diagnostic frame only. Not validated for flight.')
                    (output/'diagnostic_transform.json').write_text(json.dumps(profile, indent=2)+'\n')
                    bridge = ExtposBridge(profile)
                    with (output/'events.jsonl').open('x') as events:
                        phases = [
                            ('stationary', 'Return to START, level at original heading. Hold still.'),
                            ('hand_movement', 'Move slowly UP/back, FORWARD/back, LEFT/back near START. Keep level and heading fixed.'),
                            ('cover_recovery', 'Hold at START. Show marker first 5 seconds, cover around seconds 5-12, then uncover and hold still.'),
                        ]
                        if args.with_follower:
                            phases = [('combined_follower', 'Set the level drone down securely at START. Follow cues for entering view, covering only the marker, uncovering, and stepping out.')]
                        if latency_log:
                            phases = [('latency_sweep', 'Begin at START. Sweep continuously up and down when cued.')]
                        for label, instruction in phases:
                            print('\n'+instruction+' Feed is OFF while waiting.', flush=True)
                            report['current_stage'] = 'test_'+label
                            ready('Estimator test '+label, guide, 'Return to START during countdown. '+instruction)
                            check_radio()
                            if label in ('stationary', 'combined_follower', 'latency_sweep'):
                                print('Keep holding START: preparing the estimator before the timed test.', flush=True)
                                reset_estimator(cf, args.configure_ekf, report['parameter_writes'])
                                check_radio()
                            started = time.monotonic()
                            result = dict(label=label, host_started_s=started, status='in_progress',
                                          positions_sent=0, blocked=0, idle_polls=0)
                            report['phases'].append(result)
                            try:
                                with ExitStack() as stack:
                                    follower = proposal_log = None
                                    if args.with_follower:
                                        follower = stack.enter_context(BenchFollower(
                                            output/'follower', args.follower_host, args.follower_interface, args.phase_seconds))
                                        proposal_log = stack.enter_context((output/'combined_proposals.jsonl').open('x'))
                                    feed_phase(camera, bridge, cf.extpos.send_extpos, state, check_radio,
                                               label, args.phase_seconds, events, counts=result, guide=guide,
                                               follower=follower, proposal_log=proposal_log)
                                    if follower and not result['both_current_rows']:
                                        raise RuntimeError('No overlap between current model proposals and current position feed.')
                                result['status'] = 'completed'
                            finally:
                                result['host_finished_s'] = time.monotonic()
                                report['positions_sent'] = sum(p['positions_sent'] for p in report['phases'])
                            print(f'{label.upper()} FINISHED. Feed is OFF. Wait for the next test instructions.', flush=True)
                            guide.show('TEST FINISHED', 'Feed OFF. Return to START for the next countdown.', stage=label, color='green')
                            guide.hold(2)
                            if guide.automatic:
                                report['operator_notes'][label] = None
                            else:
                                report['operator_notes'][label] = input('Notes (e.g. missed cue, late cover, moved phone) [Enter=none reported]: ').strip()
                    if not report['positions_sent']:
                        raise RuntimeError('Session sent no positions; integration remains unvalidated.')
                    if guide.automatic:
                        guide.show('ALL TESTS FINISHED', 'Feed OFF. Return to the terminal for optional notes and the session folder.', color='green')
                        report['session_notes'] = input('Optional notes for the whole session [Enter=none reported]: ').strip()
                finally:
                    cfg.stop()
    finally:
        camera.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--host', default='172.20.10.1')
    parser.add_argument('--uri')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--bench-radio', action='store_true')
    mode.add_argument('--camera-relative', action='store_true',
                      help='combine live model and camera-relative XYZ with one stationary START, no radio')
    parser.add_argument('--plan-only', action='store_true')
    parser.add_argument('--motor-safety', choices=['props-removed', 'mixed-two-two'])
    parser.add_argument('--configure-ekf', action='store_true')
    parser.add_argument('--with-follower', action='store_true', help='single combined feed and logged AI Deck proposal phase')
    parser.add_argument('--latency-log', action='store_true', help='record onboard input and estimate telemetry during a continuous vertical sweep')
    parser.add_argument('--marker-mm', type=float, default=80, help='measured side of the black square')
    parser.add_argument('--corner-mode', choices=['legacy', 'scale-aware-v2', 'fast'], default='scale-aware-v2')
    parser.add_argument('--follower-host', default='192.168.4.1')
    parser.add_argument('--follower-interface', default='wlp0s20f3')
    parser.add_argument('--phase-seconds', type=float, default=30)
    parser.add_argument('--stage-delay', type=int, default=10, help='seconds before each stage, default 10')
    parser.add_argument('--manual-stages', action='store_true', help='restore ready prompts before every stage')
    parser.add_argument('--no-cue-window', action='store_true', help='explicit terminal-only fallback')
    args = parser.parse_args()
    if not math.isfinite(args.phase_seconds) or not 20 <= args.phase_seconds <= 60:
        parser.error('phase-seconds must be in [20,60]')
    if not 5 <= args.stage_delay <= 60:
        parser.error('stage-delay must be in [5,60]')
    if not math.isfinite(args.marker_mm) or args.marker_mm <= 0:
        parser.error('marker-mm must be finite and positive')
    if args.latency_log and (args.with_follower or args.camera_relative):
        parser.error('choose one of --latency-log, --with-follower or --camera-relative')
    live = (args.bench_radio or args.camera_relative) and not args.plan_only
    if args.camera_relative and (args.uri or args.configure_ekf):
        parser.error('--camera-relative uses no radio URI or estimator settings')
    if live and not args.motor_safety:
        parser.error('live bench requires a --motor-safety arrangement')
    if live and args.bench_radio and (not args.uri or not args.uri.startswith('radio://')):
        parser.error('live bench requires explicit radio:// URI and --motor-safety arrangement')
    if live and not sys.stdin.isatty():
        parser.error('live bench requires an interactive terminal')
    if hashlib.sha256(CALIBRATION.read_bytes()).hexdigest() != CALIBRATION_HASH:
        parser.error('Reviewed calibration hash differs.')
    output = safe_new_directory(args.output or ROOT/'data'/('iphone-estimator-integration-'+datetime.now().strftime('%Y%m%d-%H%M%S-%f')))
    test_stages = ['combined_follower'] if args.with_follower else ['stationary', 'hand_movement', 'cover_recovery']
    if args.latency_log:
        test_stages = ['latency_sweep']
    planned_stages = (['camera_start', 'align_origin', 'combined_camera_relative'] if args.camera_relative else
                      ['radio_log_only', 'camera_start', 'align_origin', 'align_up',
                       'align_forward', 'align_left', 'confirm_alignment', *test_stages])
    report = dict(schema_version='integrated-estimator-bench.v1', status='planned',
                  created_utc=datetime.now(timezone.utc).isoformat(), uri=args.uri,
                  mode='live_user_run' if live else 'plan_only', motor_safety=args.motor_safety,
                  configure_ekf=args.configure_ekf, parameter_writes=[], phases=[], positions_sent=0,
                  estimator_samples=0, operator_notes={}, phase_seconds=args.phase_seconds,
                  planned_stages=planned_stages, camera_relative=args.camera_relative,
                  with_follower=args.with_follower or args.camera_relative, latency_log=args.latency_log,
                  marker_mm=args.marker_mm, corner_mode=args.corner_mode, motor_commands_sent=0,
                  start_delay_seconds=args.stage_delay, automatic_stages=not args.manual_stages,
                  visual_cue_window=not args.no_cue_window,
                  calibration_sha256=CALIBRATION_HASH, valid_for_control=False, flight_ready=False,
                  sensor_age_known=False, body_offset_applied=False,
                  limitations=('Camera-relative marker XYZ and model proposal logs. No estimator feed.' if args.camera_relative else
                               'Manual diagnostic frame and marker-center feed only. Keyboard q/Enter or Ctrl+C stops this feed, not a flight emergency-stop system.'))
    print('Session folder:', output, flush=True)
    try:
        if live:
            report['status'] = 'in_progress'
            run_session(args, output, report)
            report['status'] = 'completed_pending_offline_review'
        else:
            print('Plan only: no prompts, camera, GUI, route queries, radio or subprocess opened.')
    except (KeyboardInterrupt, EOFError):
        report['status'] = 'operator_interrupted'
    except Exception as error:
        report.update(status='failed', error=f'{type(error).__name__}: {error}')
    finally:
        (output/'summary.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
        print('Send this entire session folder for review:', output, flush=True)
        print('Status:', report['status'], report.get('error', ''), flush=True)
    return 0 if report['status'] in ('planned', 'completed_pending_offline_review') else 1


if __name__ == '__main__':
    raise SystemExit(main())
