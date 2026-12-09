#!/usr/bin/env python3
"""Read the Crazyflie battery over the radio. Sends no motor or flight commands.

    python -B tools/battery_check.py           # one reading, then exit
    python -B tools/battery_check.py --watch   # keep printing (e.g. while charging)

For a true resting reading, unplug USB first: while the charger is connected the
cell voltage reads high and drops back once charging stops.
"""
import argparse
import statistics
import sys
import time

DEFAULT_RADIO_URI = 'radio://0/90/2M/E7E7E7E704'
PERIOD_MS = 100
SAMPLES = 10
TIMEOUT_S = 5.
STATES = {0: 'on battery', 1: 'CHARGING (USB)', 2: 'charged (USB)', 3: 'LOW POWER', 4: 'shutting down'}
# Rough resting single-cell LiPo curve (volts, percent), no load.
CURVE = ((3.60, 0), (3.70, 10), (3.75, 20), (3.79, 30), (3.83, 40), (3.87, 50),
         (3.92, 60), (3.97, 70), (4.03, 80), (4.10, 90), (4.20, 100))
HOVER_MIN_V = 4.0    # aruco_hover_demo.py --min-battery-v default
FOLLOW_MIN_V = 4.15  # suggested for --follow, where the AI deck streams and the battery sags more


def percent(volts):
    if volts <= CURVE[0][0]:
        return 0
    for (v0, p0), (v1, p1) in zip(CURVE, CURVE[1:]):
        if volts <= v1:
            return round(p0 + (p1 - p0) * (volts - v0) / (v1 - v0))
    return 100


def verdict(volts, charging):
    if charging:
        return 'USB is charging the cell; unplug for a resting reading before you fly.'
    if volts >= FOLLOW_MIN_V:
        return f'Good for hover and follow flights (>= {FOLLOW_MIN_V:.2f} V).'
    if volts >= HOVER_MIN_V:
        return f'OK for hover (>= {HOVER_MIN_V:.2f} V), but charge before follow flights ({FOLLOW_MIN_V:.2f} V).'
    return f'Below the {HOVER_MIN_V:.2f} V flight minimum. Charge or swap the battery.'


def line(volts, state, level):
    charging = state in (1, 2)
    return (f'{volts:.3f} V  ~{percent(volts):3d}%  (firmware {level}%)  {STATES.get(state, state)}  '
            f'->  {verdict(volts, charging)}')


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--uri', default=DEFAULT_RADIO_URI)
    parser.add_argument('--watch', action='store_true', help='keep printing once per second until Ctrl+C')
    args = parser.parse_args()

    import cflib.crtp
    from cflib.crazyflie import Crazyflie
    from cflib.crazyflie.log import LogConfig
    from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

    readings = []
    config = LogConfig('Battery check', PERIOD_MS)
    for name, kind in (('pm.vbat', 'float'), ('pm.state', 'int8_t'), ('pm.batteryLevel', 'uint8_t')):
        config.add_variable(name, kind)
    config.data_received_cb.add_callback(lambda _t, data, _c: readings.append(data))

    cflib.crtp.init_drivers()
    print(f'Connecting to {args.uri} ...')
    with SyncCrazyflie(args.uri, cf=Crazyflie()) as radio:
        radio.cf.log.add_config(config)
        config.start()
        try:
            if not args.watch:
                deadline = time.monotonic() + TIMEOUT_S
                while len(readings) < SAMPLES:
                    if time.monotonic() > deadline:
                        sys.exit('No battery readings arrived. Check the radio and try again.')
                    time.sleep(.05)
                batch = readings[:SAMPLES]
                volts = statistics.median(r['pm.vbat'] for r in batch)
                print(line(volts, batch[-1]['pm.state'], batch[-1]['pm.batteryLevel']))
                return
            print('Watching; Ctrl+C to stop.')
            while True:
                time.sleep(1.)
                batch, readings[:] = readings[:], []
                if batch:
                    volts = statistics.median(r['pm.vbat'] for r in batch)
                    print(time.strftime('%H:%M:%S '), line(volts, batch[-1]['pm.state'], batch[-1]['pm.batteryLevel']),
                          flush=True)
        except KeyboardInterrupt:
            pass
        finally:
            config.stop()
            config.delete()


if __name__ == '__main__':
    main()
