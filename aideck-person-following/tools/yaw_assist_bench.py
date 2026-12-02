"""Keyboard pilot and AI Deck yaw assist rehearsal, with optional radio bench.

Default mode uses synthetic model inputs and a fake transport. Radio mode
always sends zero thrust. Use --manual-only to skip the live model stream.
"""
from __future__ import annotations

import argparse
from contextlib import ExitStack
from dataclasses import asdict, dataclass, replace
import json
import math
from pathlib import Path
import queue
import socket
import sys
import threading
import time

if __package__:
    from .flight_emergency_stop import SafetyGate, ShutdownRequested, shutdown_signals, supervisor_callbacks
    from .follow_runtime import ModelProposalLease
    from .keyboard_hover_practice import HoverPractice
    from .monitor_aideck_follow import Receiver, connect_deck, replace_latest, results
else:
    from flight_emergency_stop import SafetyGate, ShutdownRequested, shutdown_signals, supervisor_callbacks
    from follow_runtime import ModelProposalLease
    from keyboard_hover_practice import HoverPractice
    from monitor_aideck_follow import Receiver, connect_deck, replace_latest, results


@dataclass(frozen=True)
class PilotInput:
    roll: float = 0.
    pitch: float = 0.
    yaw: float = 0.
    thrust: int = 0


def mix_yaw(pilot, assist_held, proposal):
    """Pilot inputs already use Commander units. The model can change yaw only."""
    if (not assist_held or pilot.yaw != 0 or proposal['status'] != 'model_proposal'
            or proposal['reason'] != 'turn'):
        return pilot
    rate = proposal['yaw_deg_s']
    if not math.isfinite(rate):
        return pilot
    return replace(pilot, yaw=max(-10., min(10., rate)))


def send_bench_setpoint(gate, send, command):
    # Every real or mock radio setpoint in this bench has zero thrust.
    gate.send_control(lambda: send(command.roll, command.pitch, command.yaw, 0))


def check_bench_start(supervisor, report):
    states = supervisor.read_state_list()
    report['supervisor_before'] = states
    if not states:
        raise RuntimeError('No usable supervisor state. Keep the drone level and check the radio link.')
    report['locked_before'] = 'Is locked' in states
    report['armed_before'] = 'Is armed' in states
    report['auto_armed_before'] = 'Is auto armed' in states
    if report['locked_before']:
        raise RuntimeError('Supervisor is locked. Power-cycle the propeller-free Crazyflie before retrying.')
    if any(state in states for state in ('Is flying', 'Is tumbled', 'Is crashed', 'HL control is active')):
        raise RuntimeError('Start with the Crazyflie idle, level, and clear of other flight commands.')
    # Brushed Crazyflie firmware normally arms on its own at startup.
    if report['armed_before'] and not report['auto_armed_before']:
        raise RuntimeError('Manually armed Crazyflie. Disarm before starting the zero-thrust bench.')


class LiveDeck:
    def __init__(self, host, interface, folder, seconds, *, save_inputs=False):
        self.host, self.interface, self.folder, self.seconds = host, interface, folder, seconds
        self.input_folder = folder/'model_inputs' if save_inputs else None
        self.latest = queue.Queue(maxsize=1)
        self.stopping = threading.Event()
        self.error = None

    def __enter__(self):
        if self.input_folder is not None:
            self.input_folder.mkdir()
        self.sock = connect_deck(self.host, self.interface, self.folder)
        self.reader = Receiver(self.sock, time.monotonic()+self.seconds+30,
                               self.save_model_input if self.input_folder is not None else None)
        thread = threading.Thread(target=self.read, name='yaw-bench-deck', daemon=True)
        try:
            thread.start()
        except BaseException:
            self.sock.close()
            raise
        self.thread = thread
        return self

    def save_model_input(self, record):
        if record['kind'] != 2:
            return
        from PIL import Image
        path = self.input_folder/f'{record["frame_id"]:010d}.input.png'
        with path.open('xb') as file:
            Image.frombytes('L', (128, 128), record['data']).save(file, format='PNG')

    def read(self):
        try:
            for result in results(self.reader):
                if self.stopping.is_set():
                    return
                replace_latest(self.latest, result)
        except Exception as error:
            if not self.stopping.is_set():
                self.error = f'{type(error).__name__}: {error}'

    def take(self):
        try:
            return self.latest.get_nowait()
        except queue.Empty:
            return None

    def __exit__(self, *unused):
        self.stopping.set()
        try:
            self.sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        self.sock.close()
        self.thread.join(timeout=2)


def simulated_tensor(key):
    logits = [0]*14
    logits[{1: 1, 2: 7, 0: 4}[key]] = 1
    logits[9] = 1 if key else -1
    return logits


def draw(pg, screen, font, pilot, command, proposal, held, live, practice=None, *, manual_only=False):
    screen.fill('#121922')
    title = ('RADIO BENCH · ZERO THRUST' if live else
             'KEYBOARD HOVER PRACTICE · OFFLINE' if practice is not None else 'KEYBOARD REHEARSAL · OFFLINE')
    output = (f'Output yaw {command.yaw:+.0f} deg/s    simulated thrust {command.thrust}' if practice is not None else
              f'Output yaw {command.yaw:+.0f} deg/s    radio thrust 0')
    lines = [
        (title, '#91d9ff'),
        ('Enter cuts motors' if live else 'Enter ends the rehearsal', '#ffc48d'),
        ('Hold Space for yaw assist. Q / E overrides yaw.', '#e4edf7'),
        ('W / S pitch, A / D roll, ↑ / ↓ simulated thrust', '#e4edf7'),
        ('Step to either side of the AI Deck view.' if live else '1 / 2 requests a turn. 0 clears the target.'
         + (' R resets practice.' if practice is not None else ''), '#e4edf7'),
        (f'Pilot    roll {pilot.roll:+.0f}    pitch {pilot.pitch:+.0f}    yaw {pilot.yaw:+.0f}    thrust {pilot.thrust}', '#e4edf7'),
        (f'Model   {proposal["reason"]}    assist {"held" if held else "released"}', '#a5b8ca'),
        (output, '#91d9ff'),
    ]
    if manual_only:
        lines[2] = ('Q / E turns left or right', '#e4edf7')
        lines[4] = ('Use the focused window to check each control.', '#e4edf7')
        lines[6] = ('Manual controls only', '#a5b8ca')
    for index, (label, color) in enumerate(lines):
        screen.blit(font.render(label, True, color), (22, 18+index*36))
    if practice is not None:
        practice.draw(pg, screen, font)
    pg.display.flip()


def run_loop(pg, gate, send, seconds, log, deck=None, link_lost=None, practice=None, *, manual_only=False):
    screen = pg.display.set_mode((730, 590 if practice is not None else 320))
    pg.display.set_caption('Crazyflie manual controls bench' if manual_only else 'Crazyflie yaw assist bench')
    pg.font.init()
    font = pg.font.Font(None, 27)
    clock = pg.time.Clock()
    lease = ModelProposalLease()
    frame_id = 0
    thrust = 0.
    count = 0
    deadline = time.monotonic()+seconds
    # SDL can report the initial focus gain after the first redraw.
    focused_once = False
    result = None
    live = deck is not None or link_lost is not None
    try:
        while time.monotonic() < deadline:
            dt = min(clock.tick(30)/1000, .08)
            events = pg.event.get()
            if any(e.type == pg.KEYDOWN and e.key in (pg.K_RETURN, pg.K_KP_ENTER) for e in events):
                result = gate.cut('keyboard Enter'); break
            if any(e.type == pg.QUIT for e in events):
                result = gate.cut('window closed'); break
            if link_lost is not None and link_lost.is_set():
                result = gate.cut('radio link lost'); break
            focused = pg.key.get_focused()
            focus_lost = any(event.type == pg.WINDOWFOCUSLOST for event in events)
            if focused_once and (not focused or focus_lost):
                result = gate.cut('window lost focus'); break
            if not focused:
                empty = PilotInput()
                draw(pg, screen, font, empty, empty, lease.sample(time.monotonic()), False, live, practice,
                     manual_only=manual_only)
                # Wait to enable the watchdog or send any commands until focused.
                continue
            if not focused_once:
                focused_once = True
                gate.renew_control_lease()
            if practice is not None and any(e.type == pg.KEYDOWN and e.key == pg.K_r for e in events):
                practice = HoverPractice()
                thrust = 0.
            keys = pg.key.get_pressed()
            thrust = max(0., min(60000., thrust+12000*dt*(keys[pg.K_UP]-keys[pg.K_DOWN])))
            pilot = PilotInput(10.*(keys[pg.K_d]-keys[pg.K_a]), 10.*(keys[pg.K_w]-keys[pg.K_s]),
                               25.*(keys[pg.K_q]-keys[pg.K_e]), int(thrust))
            held = not manual_only and bool(keys[pg.K_SPACE])
            if manual_only:
                now = time.monotonic()
            elif deck is not None:
                record = deck.take()
                now = time.monotonic()
                if deck.error:
                    lease.stop(deck.error)
                elif record is not None:
                    lease.offer(record['frame_id'], record['tensor'], record['host_record_received_s'], now)
            else:
                now = time.monotonic()
                mock_keys = {pg.K_0: 0, pg.K_1: 1, pg.K_2: 2}
                # Use the most recent synthetic observation in this event batch.
                for event in reversed(events):
                    if event.type == pg.KEYDOWN and event.key in mock_keys:
                        frame_id += 1
                        lease.offer(frame_id, simulated_tensor(mock_keys[event.key]), now, now)
                        break
            proposal = lease.sample(now)
            command = mix_yaw(pilot, held, proposal)
            if not gate.service_watchdog():
                break
            send_bench_setpoint(gate, send, command)
            gate.renew_control_lease()
            count += 1
            row = dict(host_checked_s=now, pilot=asdict(pilot), assist_held=held,
                       proposal=proposal, output=asdict(replace(command, thrust=0)))
            if practice is not None:
                practice.step(command, dt)
                row['simulation'] = asdict(practice)
            log.write(json.dumps(row, allow_nan=False)+'\n')
            log.flush()
            draw(pg, screen, font, pilot, command, proposal, held, live, practice, manual_only=manual_only)
    finally:
        if not gate.latched:
            result = gate.cut('bench ended')
    return dict(ticks_sent=count, stop_reason=gate.reason, stop_result=result)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--bench-radio', action='store_true')
    mode.add_argument('--practice', action='store_true', help='offline keyboard hover and landing practice')
    parser.add_argument('--props-off', action='store_true')
    parser.add_argument('--manual-only', action='store_true', help='check keyboard controls with yaw assist disabled')
    parser.add_argument('--save-inputs', action='store_true', help='save received AI Deck model inputs locally for framing review')
    parser.add_argument('--uri', default='radio://0/90/2M/E7E7E7E704')
    parser.add_argument('--host', default='192.168.4.1')
    parser.add_argument('--interface', default='wlp0s20f3')
    parser.add_argument('--seconds', type=float, default=45)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(argv)
    if not math.isfinite(args.seconds) or not 0 < args.seconds <= 120:
        parser.error('seconds must be in (0, 120]')
    if args.manual_only and args.save_inputs:
        parser.error('--save-inputs requires the AI Deck stream')
    if args.bench_radio:
        if not args.props_off or not args.uri.startswith('radio://') or not sys.stdin.isatty():
            parser.error('radio bench requires --props-off, a radio URI and an interactive terminal')
        print('Power off the drone and remove all four propellers. Close cfclient and any other radio or AI Deck client.')
        if input('Type disabled to confirm all four propellers are removed: ').strip().lower() != 'disabled':
            return 1
        print('Power on and connect Crazyradio.')
        if not args.manual_only:
            print('Connect to the AI Deck Wi-Fi with Wi-Fi power saving off.')
        if input('Type ready to begin the zero-thrust test: ').strip().lower() != 'ready':
            return 1
    args.output.mkdir(parents=True, exist_ok=False)

    import pygame as pg
    pg.display.init()
    live = args.bench_radio
    practice = HoverPractice() if args.practice else None
    session_mode = 'radio_zero_thrust' if live else 'offline_hover_practice' if practice is not None else 'offline_synthetic'
    report = dict(mode=session_mode, manual_only=args.manual_only, status='started',
                  thrust_sent=0, arming_requests_sent=0, locked_before=None, locked_after=None)
    gate = None
    try:
        with ExitStack() as stack, shutdown_signals():
            deck = None
            lost = threading.Event()
            if live:
                import cflib.crtp
                from cflib.crazyflie import Crazyflie
                from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
                cflib.crtp.init_drivers()
                if not args.manual_only:
                    deck = stack.enter_context(LiveDeck(args.host, args.interface, args.output, args.seconds,
                                                       save_inputs=args.save_inputs))
                cf = stack.enter_context(SyncCrazyflie(args.uri, cf=Crazyflie(rw_cache=str(args.output/'cf_cache')))).cf
                cf.connection_lost.add_callback(lambda *unused: lost.set())
                cf.disconnected.add_callback(lambda *unused: lost.set())
                if cf.platform.get_protocol_version() < 12:
                    raise RuntimeError('This bench needs supervisor protocol 12 or newer for lock readback')
                check_bench_start(cf.supervisor, report)
                emergency, watchdog = supervisor_callbacks(cf)
                send = cf.commander.send_setpoint
            else:
                emergency = watchdog = lambda: None
                send = lambda *unused: None
            gate = SafetyGate(emergency, watchdog)
            with (args.output/'commands.jsonl').open('x') as log:
                report.update(run_loop(pg, gate, send, args.seconds, log, deck, lost if live else None,
                                       practice, manual_only=args.manual_only))
            if live and not lost.is_set():
                time.sleep(.12)  # Let cflib's initial supervisor state cache expire.
                report['supervisor_after'] = cf.supervisor.read_state_list()
                if report['supervisor_after']:
                    report['locked_after'] = 'Is locked' in report['supervisor_after']
            report['status'] = 'finished'
    except (KeyboardInterrupt, ShutdownRequested):
        report['status'] = 'interrupted'
        return 1
    except Exception as error:
        report.update(status='failed', error=f'{type(error).__name__}: {error}')
        return 1
    finally:
        pg.quit()
        if gate is not None:
            report['stop_reason'] = gate.reason
        (args.output/'summary.json').write_text(json.dumps(report, indent=2)+'\n')
        print('Bench result', args.output, report, flush=True)
    return 1 if live and not report['locked_after'] else 0


if __name__ == '__main__':
    raise SystemExit(main())
