"""USER-RUN unpowered close mounted-marker axis/visibility check; no radio.

Each clip requires typed ready and a five-second countdown.
--plan-only opens no stream, GUI, route query or aircraft connection.
"""
from medium_motion_test import main as run_camera_protocol


def main():
    return run_camera_protocol(protocol='mounted-axes')


if __name__ == '__main__':
    raise SystemExit(main())
