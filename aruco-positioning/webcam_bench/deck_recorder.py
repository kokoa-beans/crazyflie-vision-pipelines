"""Background saver for AI-Deck images. No camera, radio or control APIs.

The deck reader hands each result and its images over with a non-blocking put.
All disk work, and the live window snapshot, happen on one low-priority daemon
thread. If that thread falls behind, frames are dropped and counted; nothing
upstream ever waits on it.

Saved per session folder (raw bytes, no encoding in flight):
  deck_frames.bin    raw 324x244 camera images and 128x128 model inputs, back to back
  deck_frames.jsonl  one line per result: frame id, receipt time, tensor, byte offsets
Export them afterwards with tools/export_deck_frames.py.
"""
import json
import os
from pathlib import Path
import queue
import threading


RAW_SHAPE = (324, 244)
MODEL_INPUT_SHAPE = (128, 128)
QUEUE_FRAMES = 16
BACKGROUND_NICE = 19
FRAMES_FILENAME = 'deck_frames.bin'
INDEX_FILENAME = 'deck_frames.jsonl'


class DeckRecorder:
    def __init__(self, folder, preview=None):
        self.folder, self.preview = Path(folder), preview
        self.queue = queue.Queue(maxsize=QUEUE_FRAMES)
        self.saved = self.dropped = self.errors = self.preview_errors = 0
        self.thread = None

    def start(self):
        self.thread = threading.Thread(target=self._run, name='deck-recorder', daemon=True)
        self.thread.start()
        return self

    def submit(self, result, raw=None, model_input=None):
        """Called by the deck reader. Never blocks and never raises for a full queue."""
        item = dict(frame_id=result['frame_id'], received_s=result['host_record_received_s'],
                    tensor=list(result['tensor']), raw=raw, model_input=model_input)
        try:
            self.queue.put_nowait(item)
        except queue.Full:
            self.dropped += 1

    def close(self, timeout_s=2.):
        if self.thread is None:
            return
        try:
            self.queue.put(None, timeout=timeout_s)
        except queue.Full:
            pass
        self.thread.join(timeout=timeout_s)

    def summary(self):
        return dict(frames_saved=self.saved, frames_dropped=self.dropped, save_errors=self.errors,
                    preview_errors=self.preview_errors,
                    still_running=self.thread is not None and self.thread.is_alive())

    def _lower_priority(self):
        # On Linux each thread has its own nice value; this only demotes the saver.
        try:
            os.setpriority(os.PRIO_PROCESS, threading.get_native_id(), BACKGROUND_NICE)
        except (AttributeError, OSError):
            pass

    def _run(self):
        self._lower_priority()
        from webcam_bench.deck_preview import write_deck_view
        frames = index = None
        try:
            frames = (self.folder / FRAMES_FILENAME).open('xb')
            index = (self.folder / INDEX_FILENAME).open('x')
        except OSError:
            self.errors += 1
        offset = 0
        while True:
            item = self.queue.get()
            if item is None:
                break
            if frames is not None:
                try:
                    entry = dict(frame_id=item['frame_id'], received_s=item['received_s'], tensor=item['tensor'])
                    for name, data, shape in (('raw', item['raw'], RAW_SHAPE),
                                              ('model_input', item['model_input'], MODEL_INPUT_SHAPE)):
                        if data is not None and len(data) == shape[0] * shape[1]:
                            frames.write(data)
                            entry[name] = dict(offset=offset, width=shape[0], height=shape[1])
                            offset += len(data)
                    frames.flush()
                    index.write(json.dumps(entry, allow_nan=False) + '\n')
                    index.flush()
                    self.saved += 1
                except (OSError, ValueError):
                    self.errors += 1
            if self.preview is not None:
                try:
                    write_deck_view(self.preview, item['frame_id'], item['tensor'], item['received_s'],
                                    item['model_input'])
                except (OSError, ValueError):
                    self.preview_errors += 1
        for handle in (frames, index):
            if handle is not None:
                handle.close()
