"""Read-only, propeller-free height estimate test. Default prints the protocol."""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import queue
import statistics
import sys
import threading
import time


CHANNELS = ('stateEstimate.z', 'baro.asl')
PHASES = (
    ('low', 'Leave the drone on the marked LOW spot.', 0, 15, 60),
    ('high', 'Move the drone by hand to the HIGH support and set it down level.', 20, 10, 20),
    ('return', 'Move the drone back to the exact marked LOW spot and set it down level.', 20, 10, 20),
)
DRIFT_WINDOW_S = 10


def print_protocol(manual_stages):
    print('Prepare two stable, level supports before powering up. Mark the exact LOW spot.')
    print('Plug in Crazyradio and close other Crazyflie clients. The script reads height telemetry only.')
    print('Use a quiet spot away from fans and vents. Leave the drone untouched during each HOLD.')
    print('There is one ready prompt after power-up. Take as long as you need before answering.')
    for index, (_, action, move, settle, hold) in enumerate(PHASES, start=1):
        prep = ('Waits for ready after you set the drone down. ' if manual_stages and move else
                f'{move}s to move. ' if move else '')
        print(f'{index}. {action} {prep}{settle}s to settle, then {hold}s hands off.')
    print('Ctrl+C stops logging and saves the available data.', flush=True)


def summarize(samples, expected_rise_m):
    result = {}
    for channel in CHANNELS:
        phases = {}
        for name, values in samples.items():
            series = [row[channel] for row in values]
            if not series:
                raise ValueError(f'No telemetry samples in {name}')
            phases[name] = dict(samples=len(series), median_m=statistics.median(series),
                                peak_to_peak_m=max(series)-min(series))
            if name == 'low' and 'host_received_s' in values[0]:
                first_s, last_s = values[0]['host_received_s'], values[-1]['host_received_s']
                early = [row[channel] for row in values if row['host_received_s'] < first_s+DRIFT_WINDOW_S]
                late = [row[channel] for row in values if row['host_received_s'] > last_s-DRIFT_WINDOW_S]
                if last_s-first_s >= 2*DRIFT_WINDOW_S:
                    phases[name].update(drift_window_s=DRIFT_WINDOW_S,
                                        first_window_samples=len(early), last_window_samples=len(late),
                                        late_minus_early_m=statistics.median(late)-statistics.median(early))
        low, high, back = (phases[name]['median_m'] for name, *_ in PHASES)
        measured_rise_m = high-low
        result[channel] = dict(holds=phases, measured_rise_m=measured_rise_m,
                               rise_error_m=None if expected_rise_m is None else measured_rise_m-expected_rise_m,
                               return_offset_m=back-low)
    return result


def capture(link, cfg, output, expected_rise_m, *, manual_stages=False):
    """Keep waits bounded on missing data and retain individual samples on failure."""
    pending = queue.Queue(maxsize=100)
    sampling = threading.Event()
    errors = []

    def on_data(timestamp, values, unused):
        if not sampling.is_set():
            return
        try:
            pending.put_nowait((time.monotonic(), timestamp, dict(values)))
        except queue.Full:
            errors.append('Telemetry queue overflow')

    cfg.data_received_cb.add_callback(on_data)
    cfg.error_cb.add_callback(lambda unused, error: errors.append(str(error)))
    link.cf.log.add_config(cfg)
    samples = {name: [] for name, *_ in PHASES}
    cfg.start()
    try:
        with (output/'height.jsonl').open('x') as log:
            for index, (name, cue, move, settle, hold) in enumerate(PHASES, start=1):
                print(f'\n[{index}/{len(PHASES)}] {cue}', flush=True)
                if manual_stages and move:
                    if input('Type ready once the drone is down and your hands are clear: ').strip().lower() != 'ready':
                        raise KeyboardInterrupt
                    move = 0
                started = time.monotonic()
                settle_start = started+move
                hold_start = settle_start+settle
                deadline = hold_start+hold
                last_receipt = started
                shown = None
                sampling.set()
                while time.monotonic() < deadline:
                    now = time.monotonic()
                    if not link.is_link_open() or errors or now-last_receipt > 2:
                        raise RuntimeError(f'Telemetry interrupted during {name}. {errors}')
                    if now < settle_start:
                        cue, remaining = 'MOVE NOW', math.ceil(settle_start-now)
                    elif now < hold_start:
                        cue, remaining = 'HANDS OFF · settling', math.ceil(hold_start-now)
                    else:
                        cue, remaining = 'HOLD STILL · recording', math.ceil(deadline-now)
                    if shown is None or shown[0] != cue or (remaining != shown[1] and remaining in (30, 20, 15, 10, 5, 3, 2, 1)):
                        print(f'{cue} · {remaining}s left', flush=True)
                        shown = cue, remaining
                    try:
                        received, timestamp, values = pending.get(timeout=.1)
                    except queue.Empty:
                        continue
                    if received < started or received >= deadline:
                        continue
                    last_receipt = received
                    measurement = {key: float(values[key]) for key in CHANNELS}
                    if not all(math.isfinite(value) for value in measurement.values()):
                        raise RuntimeError(f'Non-finite height telemetry during {name}')
                    is_hold = received >= hold_start
                    row = dict(phase=name, hold=is_hold, host_received_s=received,
                               device_log_timestamp_ms=timestamp, **measurement)
                    log.write(json.dumps(row, allow_nan=False)+'\n')
                    if is_hold:
                        samples[name].append(dict(host_received_s=received, **measurement))
                sampling.clear()
                log.flush()
                if len(samples[name]) < hold*5:
                    raise RuntimeError(f'Insufficient height samples during {name}')
                print(f'{name.upper()} COMPLETE', flush=True)
    finally:
        sampling.clear()
        if link.is_link_open():
            cfg.stop()
    return summarize(samples, expected_rise_m)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bench-radio', action='store_true')
    parser.add_argument('--props-off', action='store_true')
    parser.add_argument('--uri', default='radio://0/90/2M/E7E7E7E704')
    parser.add_argument('--rise-m', type=float, help='measured height difference between two stable supports, if known')
    parser.add_argument('--manual-stages', action='store_true', help='wait for ready after each move, with no move deadline')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args(argv)
    if not args.bench_radio:
        print_protocol(args.manual_stages)
        print('Pass the measured difference with --rise-m if you know it.')
        return 0
    if not args.props_off or not args.uri.startswith('radio://') or not sys.stdin.isatty():
        parser.error('radio bench requires --props-off, a radio URI and an interactive terminal')
    if args.output is None:
        parser.error('radio bench requires a new --output folder')
    if args.rise_m is not None and (not math.isfinite(args.rise_m) or args.rise_m <= 0):
        parser.error('--rise-m must be finite and positive when supplied')
    if args.output.exists():
        parser.error('choose a new output folder')
    print_protocol(args.manual_stages)
    print('With power disconnected, remove all four propellers and close other Crazyflie clients.')
    if input('Type disabled to confirm all four propellers are removed: ').strip().lower() != 'disabled':
        return 1
    if input('Power up on the lower surface. Type ready when the drone is level and still: ').strip().lower() != 'ready':
        return 1
    args.output.mkdir(parents=True)
    report = dict(status='started', reference_rise_m=args.rise_m, read_only=True,
                  reference_rise_known=args.rise_m is not None, manual_stages=args.manual_stages,
                  motor_commands_sent=0, flight_tested=False)
    try:
        import cflib.crtp
        from cflib.crazyflie import Crazyflie
        from cflib.crazyflie.log import LogConfig
        from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

        cflib.crtp.init_drivers()
        radio = Crazyflie(rw_cache=str(args.output/'cf_cache'))
        with SyncCrazyflie(args.uri, cf=radio) as link:
            cfg = LogConfig(name='Hover height bench', period_in_ms=100)
            for channel in CHANNELS:
                cfg.add_variable(channel, 'float')
            report['measurements'] = capture(link, cfg, args.output, args.rise_m, manual_stages=args.manual_stages)
        report['status'] = 'completed_pending_review'
    except (KeyboardInterrupt, EOFError):
        report['status'] = 'interrupted'
    except Exception as error:
        report.update(status='failed', error=f'{type(error).__name__}: {error}')
    finally:
        (args.output/'summary.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
        print('Height bench result', args.output, report['status'], report.get('error', ''), flush=True)
    return 0 if report['status'] == 'completed_pending_review' else 1


if __name__ == '__main__':
    raise SystemExit(main())
