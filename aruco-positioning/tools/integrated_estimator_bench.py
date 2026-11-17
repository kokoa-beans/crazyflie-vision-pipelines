"""USER-RUN camera/radio estimator integration; no arming or movement commands.

Defaults to plan-only. Radio operation needs --bench-radio, a URI, a declared
propulsion-disabled arrangement and interactive confirmations. Camera runs in
system Python; this runner uses the existing cflib host Python environment.
"""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time

from distance_test import ROOT, CALIBRATION, CALIBRATION_HASH, command
from external_position_bench import tail_new_rows
from webcam_bench.bench_alignment import fit_diagnostic_frame, stable_center
from webcam_bench.extpos_bridge import ExtposBridge, deliver_diagnostic, vector
from webcam_bench.files import safe_new_directory


def ready(label):
    while True:
        answer = input(f'{label}: type ready, or q to stop: ').strip().lower()
        if answer in ('q', 'quit'):
            raise KeyboardInterrupt
        if answer == 'ready':
            break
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
    def __init__(self, output, host):
        self.folder = output/'camera'
        self.frames = self.folder/'frames.jsonl'
        self.cmd = command(self.folder, host)+['--corner-mode', 'scale-aware-v2']
        self.cmd[0] = '/usr/bin/python3'
        self.cmd[self.cmd.index('--seconds')+1] = '900'
        self.cmd[self.cmd.index('--save-frame-every')+1] = '5'
        self.process = self.stream = self.transcript = None

    def start(self):
        self.transcript = (self.folder.parent/'camera_console.log').open('x')
        self.process = subprocess.Popen(self.cmd, cwd=ROOT, stdout=self.transcript,
                                        stderr=subprocess.STDOUT, start_new_session=True)
        deadline = time.monotonic()+20
        while not self.frames.exists():
            self.check()
            if time.monotonic() > deadline:
                raise TimeoutError('Camera log not created within 20 s; inspect camera_console.log.')
            time.sleep(.05)
        self.stream = self.frames.open('rb')
        self.reset_tail()

    def check(self):
        if self.process is None or self.process.poll() is not None:
            raise RuntimeError('Camera stopped; inspect camera_console.log. No further positions sent.')

    def reset_tail(self):
        self.stream.seek(0, 2)
        self.rows = tail_new_rows(self.stream)

    def next(self):
        self.check()
        return next(self.rows)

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


def collect_center(camera, check_radio):
    camera.reset_tail()  # Discard all frames that arrived during prompts/countdown.
    deadline = time.monotonic()+12
    points, previous_time, previous_index, began = [], None, None, None
    last_notice = -math.inf
    while time.monotonic() < deadline:
        check_radio()
        row = camera.next()
        if row is None:
            time.sleep(.02)
            continue
        now = time.monotonic()
        point = fresh_position(row, now)
        received, index = row.get('host_payload_received_s'), row.get('capture_index')
        if (point is None or not isinstance(index, int) or index < 0 or
                (previous_time is not None and not 0 < received-previous_time <= .25) or
                (previous_index is not None and index <= previous_index)):
            points, previous_time, previous_index, began = [], None, None, None
            if now-last_notice > 1:
                print('Waiting for fresh accepted XYZ; keep marker close, flat and fully visible.', flush=True)
                last_notice = now
            continue
        previous_time, previous_index = received, index
        began = received if began is None else began
        points.append(point)
        if received-began >= 2 and len(points) >= 12:
            return stable_center(points)
    raise TimeoutError('No stable accepted XYZ sample in 12 s; no external positions have been sent.')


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


def feed_phase(camera, bridge, send, state, check_radio, label, seconds, events, counts=None):
    import select
    if counts is None:
        counts = dict(positions_sent=0, blocked=0, idle_polls=0)
    camera.reset_tail()
    end, next_status = time.monotonic()+seconds, 0
    last_sent, last_target = None, None
    while time.monotonic() < end:
        check_radio()
        readable, _, _ = select.select([sys.stdin], [], [], 0)
        if readable and sys.stdin.readline().strip().lower() == 'q':
            raise KeyboardInterrupt
        row = camera.next()
        now = time.monotonic()
        if row is None:
            counts['idle_polls'] += 1
            time.sleep(.02)
        else:
            result = bridge.update(row, now)
            # No stale sample is resent, extrapolated or held through a rejection.
            if deliver_diagnostic(result, send):
                counts['positions_sent'] += 1
                last_sent = now
                last_target = result['world_marker_m']
            else:
                counts['blocked'] += 1
            events.write(json.dumps(dict(phase=label, host_checked_s=now,
                                         capture_index=row.get('capture_index'), **result), allow_nan=False)+'\n')
            events.flush()
        if now >= next_status:
            sending = last_sent is not None and now-last_sent <= .25
            print(f"{label} t={seconds-(end-now):.1f}s: sent={counts['positions_sent']} blocked={counts['blocked']} "
                  f"feed={'recent packet' if sending else 'NO CURRENT FEED'} "
                  f"aruco={last_target if sending else None} estimate={state.get('latest')}", flush=True)
            next_status = now+1
    return counts


def run_session(args, output, report):
    # Hardware imports occur only after explicit runtime flags and confirmations.
    safety = confirm_safety(args.motor_safety)
    report['propulsion_disabled_confirmation'] = safety
    print('Fixed phone, rear main 1x, USB tether on, DroidCam foreground; upright 80 mm ID 1 facing phone.')
    print('Choose room FORWARD as the drone nose direction. Keep drone level at a close START position.')
    print('You may now power the propulsion-disabled drone at START. Connect Crazyradio; keep cfclient closed.')
    print('Optional --configure-ekf permits ONLY stabilizer.estimator=2 and kalman.resetEstimation=1/0.')
    ready('Connect radio and log onboard estimator (no external positions yet)')
    import cflib.crtp
    from cflib.crazyflie import Crazyflie
    from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
    from cflib.crazyflie.log import LogConfig
    cflib.crtp.init_drivers()
    camera = LiveCamera(output, args.host)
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
            cfg = LogConfig('ArUco integration', 100)
            for name in ('stateEstimate.x', 'stateEstimate.y', 'stateEstimate.z'):
                cfg.add_variable(name, 'float')
            # Position plus attitude fits in one 24-byte log packet when available.
            for name in ('stabilizer.roll', 'stabilizer.pitch', 'stabilizer.yaw'):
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
                    ready('Start camera within this same integration session')
                    check_radio()
                    camera.start()
                    points = {}
                    instructions = [
                        ('origin', 'At START, keep level and still; nose points chosen FORWARD.'),
                        ('up', 'From START move straight UP a hand-span; keep level and hold the endpoint.'),
                        ('forward', 'Return to START; move horizontally FORWARD along initial nose direction. Keep heading/height; hold endpoint.'),
                        ('left', 'Return to START; move horizontally LEFT relative to initial nose direction, not screen-left. Keep heading/height; hold endpoint.'),
                    ]
                    for label, instruction in instructions:
                        print('\n'+instruction+' No external positions sent yet.', flush=True)
                        ready('Align '+label)
                        points[label] = collect_center(camera, check_radio)
                        report['alignment_points_camera_m'] = points.copy()
                        print(label, points[label], flush=True)
                    profile = fit_diagnostic_frame(**points)
                    (output/'alignment_candidate.json').write_text(json.dumps(profile, indent=2)+'\n')
                    print('Observed direction shifts in diagnostic room XYZ:', profile['diagnostic_direction_checks'])
                    print('UP must be +Z, FORWARD +X, LEFT +Y. Confirm actual hand directions and unchanged phone/heading.')
                    if input('Type aligned to confirm for this motor-disabled diagnostic only, or anything else to stop: ').strip().lower() != 'aligned':
                        raise KeyboardInterrupt
                    profile.update(alignment_confirmed=True,
                                   alignment_notes='Operator confirmed UP, initial-nose FORWARD and LEFT in this session; manually fitted diagnostic frame only. Not validated for flight.')
                    (output/'diagnostic_transform.json').write_text(json.dumps(profile, indent=2)+'\n')
                    bridge = ExtposBridge(profile)
                    with (output/'events.jsonl').open('x') as events:
                        for label, instruction in [
                            ('stationary', 'Return to START, level at original heading. Hold still.'),
                            ('hand_movement', 'Move slowly UP/back, FORWARD/back, LEFT/back near START. Keep level and heading fixed.'),
                            ('cover_recovery', 'Hold at START. Show marker first 5 seconds, cover around seconds 5-12, then uncover and hold still.'),
                        ]:
                            print('\n'+instruction+' Feed is OFF while waiting.', flush=True)
                            ready('Estimator test '+label)
                            check_radio()
                            if label == 'stationary':
                                reset_estimator(cf, args.configure_ekf, report['parameter_writes'])
                                check_radio()
                            started = time.monotonic()
                            result = dict(label=label, host_started_s=started, status='in_progress',
                                          positions_sent=0, blocked=0, idle_polls=0)
                            report['phases'].append(result)
                            try:
                                feed_phase(camera, bridge, cf.extpos.send_extpos, state, check_radio,
                                           label, args.phase_seconds, events, counts=result)
                                result['status'] = 'completed'
                            finally:
                                result['host_finished_s'] = time.monotonic()
                                report['positions_sent'] = sum(p['positions_sent'] for p in report['phases'])
                            report['operator_notes'][label] = input('Timing, movement or obstruction notes [Enter=none reported]: ').strip()
                    if not report['positions_sent']:
                        raise RuntimeError('Session sent no positions; integration remains unvalidated.')
                finally:
                    cfg.stop()
    finally:
        camera.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--host', default='172.20.10.1')
    parser.add_argument('--uri')
    parser.add_argument('--bench-radio', action='store_true')
    parser.add_argument('--plan-only', action='store_true')
    parser.add_argument('--motor-safety', choices=['props-removed', 'mixed-two-two'])
    parser.add_argument('--configure-ekf', action='store_true')
    parser.add_argument('--phase-seconds', type=float, default=30)
    args = parser.parse_args()
    if not math.isfinite(args.phase_seconds) or not 20 <= args.phase_seconds <= 60:
        parser.error('phase-seconds must be in [20,60]')
    live = args.bench_radio and not args.plan_only
    if live and (not args.uri or not args.uri.startswith('radio://') or not args.motor_safety):
        parser.error('live bench requires explicit radio:// URI and --motor-safety arrangement')
    if live and not sys.stdin.isatty():
        parser.error('live bench requires an interactive terminal')
    if hashlib.sha256(CALIBRATION.read_bytes()).hexdigest() != CALIBRATION_HASH:
        parser.error('Reviewed calibration hash differs.')
    output = safe_new_directory(args.output or ROOT/'data'/('iphone-estimator-integration-'+datetime.now().strftime('%Y%m%d-%H%M%S-%f')))
    report = dict(schema_version='integrated-estimator-bench.v1', status='planned',
                  created_utc=datetime.now(timezone.utc).isoformat(), uri=args.uri,
                  mode='live_user_run' if live else 'plan_only', motor_safety=args.motor_safety,
                  configure_ekf=args.configure_ekf, parameter_writes=[], phases=[], positions_sent=0,
                  estimator_samples=0, operator_notes={}, phase_seconds=args.phase_seconds,
                  planned_stages=['radio_log_only', 'camera_start', 'align_origin', 'align_up',
                                  'align_forward', 'align_left', 'confirm_alignment',
                                  'stationary', 'hand_movement', 'cover_recovery'],
                  start_delay_seconds=5,
                  calibration_sha256=CALIBRATION_HASH, valid_for_control=False, flight_ready=False,
                  sensor_age_known=False, body_offset_applied=False,
                  limitations='Manual diagnostic frame and marker-center feed only. Keyboard q/Enter or Ctrl+C stops this feed, not a flight emergency-stop system.')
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
