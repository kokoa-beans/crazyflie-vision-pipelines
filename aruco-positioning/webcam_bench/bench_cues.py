"""User-run visual bench cues. No camera, radio or control APIs."""
import json
import subprocess
import time
from pathlib import Path


class StageGuide:
    def __init__(self, output, automatic=True, delay=10, window=True, camera_preview=None, *, keep_above=True,
                 deck_preview=None):
        self.output, self.automatic, self.delay = Path(output), automatic, delay
        self.window = window
        self.camera_preview = camera_preview
        self.deck_preview = deck_preview
        self.keep_above = keep_above
        self.state = self.output/'visual_cue.json'
        self.stop = self.output/'visual_stop'
        self.ready_file = self.output/'visual_ready'
        self.process = self.log = None
        self.current = {}

    def show(self, action, instruction='', stage='', color='blue', number='', feed='FEED OFF', finished=False,
             stop_button=False, progress=None, detail=''):
        current = dict(action=action, instruction=instruction, stage=stage, color=color,
                       number=str(number), feed=feed, finished=finished, stop_button=stop_button, progress=progress,
                       detail=detail)
        if self.current == current:
            return
        temp = self.state.with_suffix('.tmp')
        temp.write_text(json.dumps(current)+'\n')
        temp.replace(self.state)
        self.current = current

    def start(self):
        if not self.current:
            self.show('SETUP', 'Follow the terminal setup instructions. This window will show each next action.')
        if not self.window:
            return
        import os
        script = Path(__file__).resolve().parents[1]/'tools/bench_cue_window.py'
        self.log = (self.output/'visual_window.log').open('x')
        cmd = ['/usr/bin/python3', '-B', str(script), '--state', str(self.state),
               '--stop', str(self.stop), '--ready-file', str(self.ready_file), '--parent', str(os.getpid())]
        if self.camera_preview is not None:
            cmd += ['--camera-preview', str(self.camera_preview)]
        if self.deck_preview is not None:
            cmd += ['--deck-preview', str(self.deck_preview)]
        if not self.keep_above:
            cmd.append('--no-topmost')
        self.process = subprocess.Popen(
            cmd,
            stdin=subprocess.DEVNULL, stdout=self.log, stderr=subprocess.STDOUT, start_new_session=True)
        end = time.monotonic()+8
        while not self.ready_file.exists():
            self.check()
            if time.monotonic() > end:
                self.process.terminate()
                self.process.wait(timeout=3)
                raise RuntimeError('Cue window did not become ready; inspect visual_window.log.')
            time.sleep(.05)

    def check(self):
        if self.stop.exists():
            raise KeyboardInterrupt
        if self.process is not None and self.process.poll() is not None:
            raise RuntimeError('Cue window closed or failed; bench feed stopped. See visual_window.log.')

    def hold(self, seconds):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            self.check()
            time.sleep(.05)

    def countdown(self, label, instruction=''):
        for remaining in range(self.delay, 0, -1):
            self.check()
            self.show('GET READY', instruction or label, stage=label, color='amber', number=remaining)
            print(f'{label}: automatic start in {remaining}...', flush=True)
            self.hold(1)
        self.check()

    def finish(self, success):
        self.show('COMPLETE' if success else 'STOPPED',
                  'Feed OFF. Return to the terminal for the session folder and result.',
                  color='green' if success else 'red', finished=True)

    def close(self):
        # A finished window stays readable until the operator closes it.
        if self.log:
            self.log.close()
