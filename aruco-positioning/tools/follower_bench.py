"""Receive GAP8 predictions and log their intersection with the estimator feed."""
import json
from pathlib import Path
import queue
import socket
import sys
import threading
import time


class PositionFeed:
    """Only the latest camera row can qualify, after screening by the selected source."""
    def __init__(self, max_age_s, source='external_position_send'):
        self.max_age_s = max_age_s
        self.source = source
        self.received_s = None
        self.capture_index = None
        self.reason = 'awaiting_position'

    def observe(self, row, result, accepted):
        self.capture_index = row.get('capture_index')
        self.received_s = row['host_payload_received_s'] if accepted else None
        self.reason = 'position_current' if accepted else result['reason']

    def status(self, now):
        if self.received_s is None:
            return self.reason
        return 'position_current' if 0 <= now-self.received_s <= self.max_age_s else 'position_expired'


def gate_proposal(proposal, position, now):
    position_status = position.status(now)
    both_current = (proposal['status'] == 'model_proposal'
                    and position_status == 'position_current')
    return dict(proposal, host_checked_s=now, both_current=both_current,
                position_status=position_status, position_source=position.source,
                position_capture_index=position.capture_index,
                position_host_received_s=position.received_s,
                model_forward_m_s=proposal['forward_m_s'], model_yaw_deg_s=proposal['yaw_deg_s'],
                forward_m_s=proposal['forward_m_s'] if both_current else 0.,
                yaw_deg_s=proposal['yaw_deg_s'] if both_current else 0.)


class BenchFollower:
    """One bounded TCP reader, sharing the tested PFV1 parser and model lease."""
    def __init__(self, output, host, interface, seconds, preview=None):
        self.output, self.host, self.interface, self.seconds = output, host, interface, seconds
        # Optional window snapshot path; images are always saved by the background recorder.
        self.preview = preview
        self.images = {}
        self.recorder = None
        self.pending = queue.Queue(maxsize=1)
        self.finished = threading.Event()
        self.failure = None
        self.sock = self.reader = None
        self.results_received = 0

    def __enter__(self):
        follower_tools = Path(__file__).resolve().parents[2]/'aideck-person-following'/'tools'
        sys.path.insert(0, str(follower_tools))
        try:
            from follow_runtime import ModelProposalLease
            from monitor_aideck_follow import Receiver, connect_deck, replace_latest, results
        finally:
            sys.path.remove(str(follower_tools))

        from webcam_bench.deck_recorder import DeckRecorder
        self.output.mkdir()
        self.recorder = DeckRecorder(self.output, self.preview).start()
        self.lease = ModelProposalLease()
        try:
            self.sock = connect_deck(self.host, self.interface, self.output)
        except BaseException:
            self.recorder.close()
            raise
        self.started_s = time.monotonic()
        self.receiver = Receiver(self.sock, self.started_s+self.seconds+5, on_record=self.keep_model_input)

        def read():
            try:
                with (self.output/'results.jsonl').open('x') as log:
                    for result in results(self.receiver):
                        if self.finished.is_set():
                            return
                        log.write(json.dumps({k: v for k, v in result.items() if k != 'data'},
                                             allow_nan=False)+'\n')
                        log.flush()
                        self.results_received += 1
                        replace_latest(self.pending, result)
                        self.hand_off_images(result)
            except Exception as error:
                if not self.finished.is_set():
                    self.failure = f'{type(error).__name__}: {error}'

        try:
            self.reader = threading.Thread(target=read, name='combined-bench-gap8', daemon=True)
            self.reader.start()
        except BaseException:
            self.sock.close()
            self.recorder.close()
            raise
        return self

    def keep_model_input(self, record):
        # Kind 1 is the raw 324x244 camera image, kind 2 the 128x128 model input; the result follows.
        if record['kind'] in (1, 2):
            self.images[record['kind']] = (record['frame_id'], record['data'])

    def hand_off_images(self, result):
        # Only a reference hand-off: the recorder thread does all disk and image work.
        def image(kind):
            frame = self.images.pop(kind, None)
            return frame[1] if frame and frame[0] == result['frame_id'] else None
        raw, model_input = image(1), image(2)
        if self.recorder is not None:
            self.recorder.submit(result, raw, model_input)

    def sample(self, position):
        try:
            result = self.pending.get_nowait()
        except queue.Empty:
            result = None
        now = time.monotonic()
        if self.failure:
            self.lease.stop(self.failure)
        elif result is not None:
            self.lease.offer(result['frame_id'], result['tensor'], result['host_record_received_s'], now)
        last = self.started_s if self.lease.received_s is None else self.lease.received_s
        if now-last >= 5:
            self.lease.stop('No new model result for five seconds')
        return gate_proposal(self.lease.sample(now), position, now)

    def __exit__(self, exc_type, exc, traceback):
        self.finished.set()
        try:
            self.sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        self.sock.close()
        self.reader.join(timeout=3)
        self.recorder.close()
        (self.output/'summary.json').write_text(json.dumps(dict(
            results_received=self.results_received, reader_stopped=not self.reader.is_alive(),
            deck_images=self.recorder.summary(),
            error=self.failure or self.lease.stop_reason,
            transport_at_stop=self.receiver.diagnostics(time.monotonic())),
            indent=2, allow_nan=False)+'\n')
        if self.reader.is_alive() and exc_type is None:
            raise RuntimeError('AI Deck reader did not stop')
