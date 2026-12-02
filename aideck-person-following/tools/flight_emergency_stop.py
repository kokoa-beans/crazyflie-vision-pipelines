"""Keyboard emergency-stop bench harness; no arming or motion commands.

Default mode uses a fake transport. --bench-radio --props-off explicitly opens
one Crazyradio connection for a propeller-free emergency/watchdog test only.
Future flight code must share SafetyGate and the same Crazyflie connection;
do not run this bench harness beside a second radio client.
"""
from __future__ import annotations

import argparse
import math
import os
import select
import signal
import sys
import termios
import threading
import time
import tty
from contextlib import contextmanager


class StopLatched(RuntimeError):
    pass


class SafetyGate:
    """Serialize short, nonblocking sends and latch out control after a cut.

    A lease is renewed by the flight/control owner, never an inference worker.
    The emergency watchdog is an airborne motor CUT, not a landing facility.
    Tests of this class do not establish aircraft reception or motor response.
    """

    def __init__(self, emergency_stop, watchdog, *, clock=time.monotonic,
                 lease_seconds=0.35):
        if not math.isfinite(lease_seconds) or not 0 < lease_seconds <= 0.5:
            raise ValueError("control lease must be finite and in (0, 0.5] seconds")
        self._emergency_stop, self._watchdog = emergency_stop, watchdog
        self._clock, self._lease_seconds = clock, lease_seconds
        self._lock = threading.RLock()
        self._cut = threading.Event()
        self._deadline = None
        self._last_heartbeat = None
        self.reason = None

    @property
    def latched(self):
        return self._cut.is_set()

    def renew_control_lease(self):
        with self._lock:
            if self.latched:
                raise StopLatched("emergency stop is latched; no restart in this session")
            now = self._clock()
            if self._deadline is not None and now >= self._deadline:
                self.cut("expired control lease cannot be renewed")
                raise StopLatched("expired control lease cannot be renewed")
            self._deadline = now + self._lease_seconds

    def send_control(self, send):
        """Future sole command owner uses this for short nonblocking sends.

        No implicit lease renewal. No motion sender is supplied by this tool.
        """
        with self._lock:
            if self.latched or self._deadline is None or self._clock() >= self._deadline:
                raise StopLatched("control blocked: cut latched or control lease expired")
            try:
                return send()
            except Exception:
                self.cut("control send failed")
                raise

    def cut(self, reason):
        # Publish the latch before waiting for an in-progress send to finish.
        self._cut.set()
        failures = []
        successes = 0
        with self._lock:
            if self.reason is None:
                self.reason = str(reason)
            self._deadline = None
            # Repetition tolerates individual send errors; it is not a motor ACK.
            for _ in range(3):
                try:
                    self._emergency_stop()
                    successes += 1
                except Exception as error:
                    failures.append(f"{type(error).__name__}: {error}")
        return {"latched": True, "reason": self.reason,
                "send_calls_succeeded": successes, "send_errors": failures,
                "motor_stop_confirmed": False}

    def service_watchdog(self):
        """Call often; stop on a dead control loop or a missed service deadline.

        Reject a long pause rather than renewing an onboard watchdog which may
        already have expired. The 0.35 s lease is a conservative host setting,
        not an experimentally verified flight limit.
        """
        with self._lock:
            if self.latched:
                return False
            now = self._clock()
            if self._deadline is None or now >= self._deadline:
                self.cut("control lease expired or never established")
                return False
            if self._last_heartbeat is not None and now - self._last_heartbeat >= 0.5:
                self.cut("watchdog service interrupted")
                return False
            if self._last_heartbeat is None or now - self._last_heartbeat >= 0.1:
                try:
                    self._watchdog()
                except Exception:
                    self.cut("watchdog send failed")
                    raise
                self._last_heartbeat = now
            return True


def supervisor_callbacks(cf):
    """Use the public cflib supervisor API (includes legacy protocol fallback)."""
    supervisor = getattr(cf, "supervisor", None)
    if supervisor is None:
        raise RuntimeError("cflib with cf.supervisor required; recorded version is 0.1.34")
    return supervisor.send_emergency_stop, supervisor.send_emergency_stop_watchdog


def is_cut_key(value):
    return value in ("\r", "\n", " ", "q", "Q", "\x03")


@contextmanager
def keyboard_mode(fd):
    if not os.isatty(fd):
        raise RuntimeError("a focused interactive terminal is required")
    previous = termios.tcgetattr(fd)
    try:
        # TCSANOW leaves an already queued kill key intact.
        tty.setcbreak(fd, termios.TCSANOW)
        yield
    finally:
        termios.tcsetattr(fd, termios.TCSANOW, previous)


def keyboard_loop(gate, fd, *, seconds, link_failed=None):
    end = time.monotonic() + seconds
    try:
        gate.renew_control_lease()
        while time.monotonic() < end:
            if gate.latched:
                break
            if link_failed is not None and link_failed.is_set():
                return gate.cut("radio link failed")
            ready, _, _ = select.select([fd], [], [], 0.025)
            if ready:
                value = os.read(fd, 64)
                if not value:
                    return gate.cut("keyboard input closed")
                if any(is_cut_key(chr(byte)) for byte in value):
                    return gate.cut("keyboard emergency stop")
            # Service the previous lease before renewing: a stalled loop must
            # never conceal its missed deadline by renewing immediately.
            if not gate.service_watchdog():
                return {"latched": True, "reason": gate.reason,
                        "motor_stop_confirmed": False}
            gate.renew_control_lease()
        return gate.cut("bench deadline reached")
    finally:
        if not gate.latched:
            gate.cut("keyboard loop exited")


class ShutdownRequested(BaseException):
    pass


@contextmanager
def shutdown_signals():
    def stop(signum, frame):
        raise ShutdownRequested(f"signal {signum}")
    saved = {}
    try:
        for signum in (signal.SIGTERM, signal.SIGHUP):
            saved[signum] = signal.signal(signum, stop)
        yield
    finally:
        for signum, previous in saved.items():
            signal.signal(signum, previous)


def run_bench(cf, args, fd):
    failed = threading.Event()
    if cf is None:
        def emergency():
            print("DRY RUN: emergency-stop send", flush=True)
        watchdog = lambda: None
    else:
        emergency, watchdog = supervisor_callbacks(cf)
        cf.connection_lost.add_callback(lambda *unused: failed.set())
    gate = SafetyGate(emergency, watchdog)
    print("Enter / Space / Q / Ctrl+C cuts the motors. Keep this terminal focused.", flush=True)
    print("No arming, takeoff, landing or motion commands are available.", flush=True)
    try:
        with keyboard_mode(fd), shutdown_signals():
            result = keyboard_loop(gate, fd, seconds=args.seconds, link_failed=failed)
    except (KeyboardInterrupt, ShutdownRequested) as error:
        result = gate.cut(f"operator interrupt: {type(error).__name__}")
    finally:
        if not gate.latched:
            gate.cut("bench exited")
    print(result, flush=True)
    return 1 if result.get("send_errors") else 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bench-radio", action="store_true",
                        help="propeller-free radio test; default is offline dry run")
    parser.add_argument("--props-off", action="store_true",
                        help="confirm all four propellers physically removed for radio bench test")
    parser.add_argument("--uri", default="radio://0/90/2M/E7E7E7E704")
    parser.add_argument("--seconds", type=float, default=30)
    args = parser.parse_args(argv)
    if not math.isfinite(args.seconds) or not 0 < args.seconds <= 120:
        parser.error("seconds must be finite and in (0, 120]")
    if args.bench_radio and not args.props_off:
        parser.error("radio bench requires --props-off; never use this standalone tool during flight")
    fd = sys.stdin.fileno()
    if not os.isatty(fd):
        parser.error("use a focused interactive terminal; no radio connection opened")
    if not args.bench_radio:
        return run_bench(None, args, fd)
    # Explicit opt-in only. Importing this module and default dry run touch no radio.
    import cflib.crtp
    from cflib.crazyflie import Crazyflie
    from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
    cflib.crtp.init_drivers()
    with SyncCrazyflie(args.uri, cf=Crazyflie()) as scf:
        return run_bench(scf.cf, args, fd)


if __name__ == "__main__":
    raise SystemExit(main())
