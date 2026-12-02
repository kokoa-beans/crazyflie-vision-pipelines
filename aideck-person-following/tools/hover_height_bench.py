"""Read-only, propeller-free height estimate test. Default prints the protocol."""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import queue
import statistics
import sys
import time


CHANNELS = ('stateEstimate.z', 'baro.asl')
PHASES = (
    ('low', 'Set the drone level on the lower surface and step back.', 5, 8),
    ('high', 'Move the drone by hand to the higher surface. Set it level and step back.', 5, 8),
    ('return', 'Return the drone to the original surface. Set it level and step back.', 5, 8),
)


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
        low, high, back = (phases[name]['median_m'] for name, *_ in PHASES)
        measured_rise_m = high-low
        result[channel] = dict(holds=phases, measured_rise_m=measured_rise_m,
                               rise_error_m=None if expected_rise_m is None else measured_rise_m-expected_rise_m,
                               return_offset_m=back-low)
    return result


def capture(link, cfg, output, expected_rise_m):
    """Keep waits bounded on missing data and retain individual samples on failure."""
    pending = queue.Queue(maxsize=100)
    errors = []

    def on_data(timestamp, values, unused):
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
            for name, cue, settle, hold in PHASES:
                print(f'\n{cue} Hold still when sampling starts in {settle}s.', flush=True)
                started = time.monotonic()
                hold_start = started+settle
                deadline = hold_start+hold
                last_receipt = started
                announced = False
                while time.monotonic() < deadline:
                    now = time.monotonic()
                    if not link.is_link_open() or errors or now-last_receipt > 2:
                        raise RuntimeError(f'Telemetry interrupted during {name}. {errors}')
                    if now >= hold_start and not announced:
                        print(f'Hold now for {hold}s.', flush=True)
                        announced = True
                    try:
                        received, timestamp, values = pending.get(timeout=.1)
                    except queue.Empty:
                        continue
                    last_receipt = received
                    if received < started or received >= deadline:
                        continue
                    measurement = {key: float(values[key]) for key in CHANNELS}
                    if not all(math.isfinite(value) for value in measurement.values()):
                        raise RuntimeError(f'Non-finite height telemetry during {name}')
                    is_hold = received >= hold_start
                    row = dict(phase=name, hold=is_hold, host_received_s=received,
                               device_log_timestamp_ms=timestamp, **measurement)
                    log.write(json.dumps(row, allow_nan=False)+'\n')
                    if is_hold:
                        samples[name].append(measurement)
                log.flush()
                if len(samples[name]) < hold*5:
                    raise RuntimeError(f'Insufficient height samples during {name}')
    finally:
        if link.is_link_open():
            cfg.stop()
    return summarize(samples, expected_rise_m)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bench-radio', action='store_true')
    parser.add_argument('--props-off', action='store_true')
    parser.add_argument('--uri', default='radio://0/90/2M/E7E7E7E704')
    parser.add_argument('--rise-m', type=float, help='measured height difference between two stable supports, if known')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args(argv)
    if not args.bench_radio:
        print('Height estimate check with the propellers removed. Prepare two stable, level surfaces.')
        print('The radio bench reads the onboard estimate and barometer at low, high, and low again.')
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
    print('With power disconnected, remove all four propellers and close other Crazyflie clients.')
    if input('Type disabled to confirm all four propellers are removed: ').strip().lower() != 'disabled':
        return 1
    if input('Power up on the lower surface. Type ready when the drone is level and still: ').strip().lower() != 'ready':
        return 1
    args.output.mkdir(parents=True)
    report = dict(status='started', reference_rise_m=args.rise_m, read_only=True,
                  reference_rise_known=args.rise_m is not None, motor_commands_sent=0, flight_tested=False)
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
            report['measurements'] = capture(link, cfg, args.output, args.rise_m)
        report['status'] = 'completed_pending_review'
    except KeyboardInterrupt:
        report['status'] = 'interrupted'
    except Exception as error:
        report.update(status='failed', error=f'{type(error).__name__}: {error}')
    finally:
        (args.output/'summary.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
        print('Height bench result', args.output, report['status'], report.get('error', ''), flush=True)
    return 0 if report['status'] == 'completed_pending_review' else 1


if __name__ == '__main__':
    raise SystemExit(main())
