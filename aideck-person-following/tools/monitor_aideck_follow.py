"""Receive-only stationary model/expiry bench. Default: print a plan, no I/O.

Default mode opens no hardware. --receive-only opens the AI Deck TCP stream
and lets its already-installed camera application capture frames. User-run only.
There are no radio, arming, motion, landing or motor-stop APIs in this tool.
"""
from __future__ import annotations

import argparse
import json
import math
import queue
import socket
import struct
import subprocess
import threading
import time
import uuid
from pathlib import Path

if __package__:
    from .capture_aideck_follow import Receiver, stage_grayscale_frame
    from .follow_runtime import ModelProposalLease
else:
    from capture_aideck_follow import Receiver, stage_grayscale_frame
    from follow_runtime import ModelProposalLease


def results(receiver):
    """Support tensors-only and sampled PFV1; verify any complete image pairs."""
    raw = staged = None
    last_id = 0
    while True:
        record = receiver.record()
        kind = record['kind']
        if kind == 1:
            if raw is not None:
                raise ValueError('new raw image before prior sampled result')
            raw, staged = record, None
        elif kind == 2:
            if raw is not None:
                if record['frame_id'] != raw['frame_id'] or staged is not None:
                    raise ValueError('mismatched or duplicate sampled input')
                staged = record
        else:
            if record['frame_id'] <= last_id:
                raise ValueError('duplicate/restarted tensor ID; end session, do not reconnect automatically')
            last_id = record['frame_id']
            exact = None
            if raw is not None:
                if (staged is None or raw['frame_id'] != last_id
                        or staged['frame_id'] != last_id):
                    raise ValueError('incomplete sampled frame')
                if (raw['capture_us'] != record['capture_us']
                        or staged['capture_us'] != record['capture_us']
                        or staged['preprocess_us'] != record['preprocess_us']):
                    raise ValueError('sampled timing records do not match')
                if stage_grayscale_frame(raw['data'], 324, 244) != staged['data']:
                    raise ValueError('board preprocessing differs from reference')
                exact = True
            raw = staged = None
            yield {**record, 'tensor': list(struct.unpack('<14i', record['data'])),
                   'preprocessing_exact': exact}


def replace_latest(mailbox, value):
    """One pending result; overwrite rather than queue old intent."""
    try:
        mailbox.put_nowait(value)
        return 0
    except queue.Full:
        try:
            mailbox.get_nowait()
        except queue.Empty:
            pass
        mailbox.put_nowait(value)
        return 1


def monitor(sock, output, *, seconds, ttl_s=.35, save_images=False, no_result_timeout_s=5.):
    """The reader never renews intent. The owner samples/expunges it at 20 Hz."""
    output = Path(output)
    if not math.isfinite(seconds) or seconds <= 0:
        raise ValueError('positive finite duration required')
    if not math.isfinite(no_result_timeout_s) or no_result_timeout_s <= 0:
        raise ValueError('positive finite no-result timeout required')
    lease = ModelProposalLease(ttl_s=ttl_s)
    start = time.monotonic()
    end = start + seconds
    mailbox = queue.Queue(maxsize=1)
    finished, failed = threading.Event(), threading.Event()
    stats = dict(result_count=0, superseded_results=0, preprocessing_verified_samples=0,
                 first_frame_id=None, last_frame_id=None,
                 first_result_received_s=None, last_result_received_s=None)
    failure = []
    receiver = None
    summary = dict(status='started', proposed_only=True, valid_for_control=False,
                   motor_commands_sent=0, sensor_age_known=False,
                   session_id=str(uuid.uuid4()), session_id_scope='host connection, not aircraft boot',
                   receipt_ttl_s=ttl_s, no_result_timeout_s=no_result_timeout_s,
                   speed_cap_m_s=lease.speed_cap,
                   yaw_cap_deg_s=lease.yaw_cap, received_result_first_s=None,
                   received_result_last_s=None, consumed_results=0, proposal_rows=0, expired_rows=0)

    def read():
        nonlocal receiver
        try:
            with (output / 'records.jsonl').open('w') as records:
                def audit(record):
                    metadata = {k: v for k, v in record.items() if k != 'data'}
                    records.write(json.dumps(metadata, allow_nan=False) + '\n')
                    records.flush()
                    if save_images and record['kind'] in (1, 2):
                        from PIL import Image
                        shape = (324, 244) if record['kind'] == 1 else (128, 128)
                        suffix = 'raw' if record['kind'] == 1 else 'input'
                        # A board restart must never overwrite an earlier sample.
                        with (output / f'{record["frame_id"]:010d}.{suffix}.png').open('xb') as image:
                            Image.frombytes('L', shape, record['data']).save(image, format='PNG')
                receiver = Receiver(sock, end + 2, audit)
                for result in results(receiver):
                    if finished.is_set():
                        break
                    stats['result_count'] += 1
                    if stats['first_frame_id'] is None:
                        stats['first_frame_id'] = result['frame_id']
                        stats['first_result_received_s'] = result['host_record_received_s']
                    stats['last_frame_id'] = result['frame_id']
                    stats['last_result_received_s'] = result['host_record_received_s']
                    stats['preprocessing_verified_samples'] += result['preprocessing_exact'] is True
                    stats['superseded_results'] += replace_latest(mailbox, result)
        except Exception as error:
            if not finished.is_set():
                failure.append(f'{type(error).__name__}: {error}')
                failed.set()

    worker = threading.Thread(target=read, name='aideck-results', daemon=True)
    try:
        with (output / 'results.jsonl').open('w') as events, (output / 'proposals.jsonl').open('w') as proposals:
            worker.start()
            printed = None
            while time.monotonic() < end:
                # Reader failure has priority over a pending older result.
                if failed.is_set():
                    raise RuntimeError(failure[0])
                try:
                    result = mailbox.get_nowait()
                except queue.Empty:
                    result = None
                now = time.monotonic()
                if result is not None:
                    if failed.is_set():
                        raise RuntimeError(failure[0])
                    lease.offer(result['frame_id'], result['tensor'], result['host_record_received_s'], now)
                    metadata = {k: v for k, v in result.items() if k != 'data'}
                    events.write(json.dumps(metadata, allow_nan=False) + '\n')
                    events.flush()
                    summary['consumed_results'] += 1
                    if summary['received_result_first_s'] is None:
                        summary['received_result_first_s'] = result['host_record_received_s']
                    summary['received_result_last_s'] = result['host_record_received_s']
                last_result = lease.received_s if lease.received_s is not None else start
                if now - last_result >= no_result_timeout_s:
                    raise TimeoutError(f'no new model result for {now-last_result:.2f}s '
                                       f'(limit {no_result_timeout_s:g}s); stream stalled or model stopped')
                row = dict(lease.sample(now), host_monotonic_s=now, elapsed_s=now-start)
                proposals.write(json.dumps(row, allow_nan=False) + '\n')
                proposals.flush()
                summary['proposal_rows'] += 1
                summary['expired_rows'] += row['status'] == 'expired'
                key = row['frame_id'], row['status']
                if key != printed:
                    print(f'frame={row["frame_id"]} {row["status"]}: {row["reason"]} '
                          f'vx={row["forward_m_s"]:.3f} yaw={row["yaw_deg_s"]:.1f} PROPOSED ONLY', flush=True)
                    printed = key
                if lease.stop_reason is not None:
                    raise RuntimeError(lease.stop_reason)
                finished.wait(min(.05, max(0., end-time.monotonic())))
        summary['status'] = 'completed_pending_review'
    except BaseException as error:
        summary.update(status='failed', error=f'{type(error).__name__}: {error}')
    finally:
        lease.stop('receive-only session ended')
        stopped_s = time.monotonic()
        summary['transport_at_stop'] = (receiver.diagnostics(stopped_s)
                                        if receiver is not None and hasattr(receiver, 'diagnostics') else None)
        finished.set()
        try:
            sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        sock.close()
        if worker.ident is not None:
            worker.join(timeout=3)
            if worker.is_alive():
                summary.update(status='failed', error='reader did not terminate')
        if failure:
            summary.update(status='failed', error=failure[0])
        summary.update(stats)
        span = (stats['last_result_received_s'] - stats['first_result_received_s']
                if stats['result_count'] > 1 else 0)
        summary['host_result_hz'] = (stats['result_count']-1)/span if span > 0 else None
        summary['host_result_hz_scope'] = 'first-to-last result only; excludes startup and trailing silence'
        summary['elapsed_s'] = time.monotonic() - start
        summary['whole_run_result_hz'] = stats['result_count']/summary['elapsed_s']
        summary['last_result_age_at_stop_s'] = (None if stats['last_result_received_s'] is None
                                               else stopped_s-stats['last_result_received_s'])
        summary['final_proposal'] = lease.sample(time.monotonic())
        if not summary['result_count'] and summary['status'] == 'completed_pending_review':
            summary.update(status='failed', error='no model results received')
        (output / 'summary.json').write_text(json.dumps(summary, indent=2, allow_nan=False) + '\n')
    return summary


def connect_deck(host, interface, output):
    """Open the deck's direct Wi-Fi TCP stream for a user-run receive bench."""
    route = json.loads(subprocess.check_output(['ip', '-j', '-4', 'route', 'get', host],
                                                 text=True, timeout=3))[0]
    if route.get('dev') != interface or route.get('gateway') or not route.get('prefsrc'):
        raise RuntimeError('AI Deck must be directly reachable on selected Wi-Fi interface')
    (output / 'route.json').write_text(json.dumps(route, indent=2) + '\n')
    try:
        info = subprocess.run(['iw', 'dev', interface, 'get', 'power_save'],
                              text=True, capture_output=True, timeout=3)
        wifi_state = dict(returncode=info.returncode, stdout=info.stdout.strip(), stderr=info.stderr.strip())
    except (OSError, subprocess.TimeoutExpired) as error:
        wifi_state = dict(error=f'{type(error).__name__}: {error}')
    (output / 'wifi_power_save.json').write_text(json.dumps(wifi_state, indent=2) + '\n')
    sock = socket.create_connection((host, 5000), timeout=8, source_address=(route['prefsrc'], 0))
    try:
        sock.settimeout(.1)
    except BaseException:
        sock.close()
        raise
    return sock


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--receive-only', action='store_true')
    mode.add_argument('--plan-only', action='store_true')
    parser.add_argument('--motor-safety', choices=('props-removed', 'mixed-two-two'))
    parser.add_argument('--output', type=Path)
    parser.add_argument('--seconds', type=float, default=240)
    parser.add_argument('--ttl', type=float, default=.35)
    parser.add_argument('--no-result-timeout', type=float, default=5.,
                        help='fail if startup or model-result silence reaches this many seconds (default: 5)')
    parser.add_argument('--save-images', action='store_true')
    parser.add_argument('--host', default='192.168.4.1')
    parser.add_argument('--interface', default='wlp0s20f3')
    args = parser.parse_args(argv)
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error('seconds must be positive and finite')
    if not math.isfinite(args.no_result_timeout) or args.no_result_timeout <= 0:
        parser.error('no-result-timeout must be positive and finite')
    try:
        ModelProposalLease(ttl_s=args.ttl)
    except ValueError as error:
        parser.error(str(error))
    if not args.receive_only:
        print(json.dumps(dict(mode='plan_only', hardware_opened=False,
                              model='existing GAP8 plain_follow', seconds=args.seconds,
                              ttl_s=args.ttl, proposed_only=True, flight_ready=False,
                              no_result_timeout_s=args.no_result_timeout,
                              next='User-run stationary capture with --receive-only and motor-safety confirmation'), indent=2))
        return 0
    if args.motor_safety is None or args.output is None:
        parser.error('--receive-only requires --motor-safety and a fresh --output')
    if args.output.exists():
        parser.error('choose a new output directory; never overwrite evidence')
    print('With drone power OFF: verify all four props removed, OR two motors unplugged '
          'and the OTHER two props removed. Every motor retaining a prop must be disconnected.')
    if input(f'Type disabled to confirm {args.motor_safety}, or anything else to cancel: ').strip() != 'disabled':
        return 1
    print('Now power the stationary drone and connect laptop Wi-Fi to its existing AP. '
          'Keep iPhone USB tethering for the positioning stream/internet.')
    if input('Type ready once connected (this will receive camera data): ').strip() != 'ready':
        return 1
    args.output.mkdir(parents=True)
    try:
        sock = connect_deck(args.host, args.interface, args.output)
    except Exception as error:
        (args.output / 'summary.json').write_text(json.dumps(dict(
            status='failed', proposed_only=True, motor_commands_sent=0,
            error=f'{type(error).__name__}: {error}'), indent=2) + '\n')
        raise
    summary = monitor(sock, args.output, seconds=args.seconds, ttl_s=args.ttl, save_images=args.save_images,
                      no_result_timeout_s=args.no_result_timeout)
    print(f'Results: {args.output} ({summary["status"]}; no motor commands sent)')
    return 0 if summary['status'] == 'completed_pending_review' else 1


if __name__ == '__main__':
    raise SystemExit(main())
