"""USER-RUN external-position estimator bench. Default is offline replay only.

No arming, takeoff, setpoint, firmware or motor commands. The radio mode is
strictly propellers-removed, forwards marker-center positions for diagnostics,
and does not establish body transforms, sensor freshness or flight readiness.
"""
import argparse
from datetime import datetime,timezone
import hashlib
import json
import math
from pathlib import Path
import sys
import time

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from webcam_bench.extpos_bridge import ExtposBridge,deliver_diagnostic
from webcam_bench.files import safe_new_directory


def tail_new_rows(stream):
    """Read only complete new JSON lines. Existing lines are skipped by caller."""
    buffer=b''
    while True:
        chunk=stream.read(65536)
        if not chunk:
            yield None
            continue
        buffer+=chunk
        if len(buffer)>2*1024*1024:raise ValueError('oversized frame log line')
        lines=buffer.split(b'\n');buffer=lines.pop()
        # Coalesce queued rows: never work through an old backlog in radio mode.
        if lines:yield json.loads(lines[-1])


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--frames',type=Path,required=True)
    parser.add_argument('--transform',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--bench-radio',action='store_true')
    parser.add_argument('--props-off',action='store_true')
    parser.add_argument('--uri',help='explicit Crazyradio URI; never discovered automatically')
    parser.add_argument('--seconds',type=float,default=30)
    args=parser.parse_args()
    if not math.isfinite(args.seconds) or not 0<args.seconds<=120:parser.error('seconds must be in (0,120]')
    if args.bench_radio and (not args.props_off or not args.uri or not args.uri.startswith('radio://')):
        parser.error('radio bench requires --props-off and an explicit radio:// URI')
    config=json.loads(args.transform.read_text());bridge=ExtposBridge(config)
    if args.bench_radio and not sys.stdin.isatty():parser.error('radio bench requires an interactive user terminal')
    output=safe_new_directory(args.output)
    report=dict(schema_version='extpos-bench.v1',mode='radio_props_removed' if args.bench_radio else 'offline',
                status='started',created_utc=datetime.now(timezone.utc).isoformat(),positions_sent=0,
                diagnostic_proposals=0,blocked=0,valid_for_control=False,flight_ready=False,
                transform_sha256=hashlib.sha256(args.transform.read_bytes()).hexdigest(),
                note='Marker center only; Q/Ctrl+C stops this bench feed, not a flight emergency-stop system.')

    def run(send):
        with (output/'events.jsonl').open('x') as log:
            if not args.bench_radio:
                for line in args.frames.read_text().splitlines():
                    row=json.loads(line)
                    result=bridge.update(row,row['host_processing_finished_s'])
                    # Historical replay is never sent to the aircraft.
                    report['diagnostic_proposals']+=deliver_diagnostic(result,send)
                    report['blocked']+=result['status']=='blocked'
                    log.write(json.dumps(result,allow_nan=False)+'\n')
                return
            import select
            end=time.monotonic()+args.seconds
            with args.frames.open('rb') as stream:
                stream.seek(0,2)  # No historical frame can be sent on startup.
                iterator=tail_new_rows(stream)
                while time.monotonic()<end:
                    ready,_,_=select.select([sys.stdin],[],[],0)
                    if ready and sys.stdin.readline().strip().lower()=='q':return
                    row=next(iterator)
                    if row is None:
                        time.sleep(.02);continue
                    result=bridge.update(row,time.monotonic())
                    if deliver_diagnostic(result,send):report['positions_sent']+=1
                    else:report['blocked']+=1
                    log.write(json.dumps(result,allow_nan=False)+'\n');log.flush()
    try:
        if not args.bench_radio:
            run(lambda *position:None)
        else:
            print('All FOUR propellers must be physically removed. No arming or motion commands are sent.')
            print('Requires EKF already selected (stabilizer.estimator=2); this tool changes no parameters.')
            if input('Type ready to open the radio bench, or anything else to cancel: ').strip().lower()!='ready':
                report['status']='operator_cancelled';return 1
            for remaining in range(5,0,-1):
                print(f'Radio bench opens in {remaining}...',flush=True);time.sleep(1)
            import cflib.crtp
            from cflib.crazyflie import Crazyflie
            from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
            from cflib.crazyflie.log import LogConfig
            cflib.crtp.init_drivers()
            with SyncCrazyflie(args.uri,cf=Crazyflie()) as scf:
                scf.wait_for_params()
                if scf.cf.param.get_value('stabilizer.estimator')!='2':raise RuntimeError('EKF is not selected; no external positions sent')
                with (output/'estimator.jsonl').open('x') as state:
                    cfg=LogConfig('ArUco estimator bench',100)
                    for name in ('stateEstimate.x','stateEstimate.y','stateEstimate.z'):cfg.add_variable(name,'float')
                    def on_state(timestamp,data,unused):
                        state.write(json.dumps({'device_log_timestamp_ms':timestamp,'host_received_s':time.monotonic(),'state':data})+'\n');state.flush()
                    cfg.data_received_cb.add_callback(on_state);scf.cf.log.add_config(cfg);cfg.start()
                    try:run(scf.cf.extpos.send_extpos)
                    finally:cfg.stop()
        report['status']='completed'
    except KeyboardInterrupt:report['status']='operator_interrupted'
    except Exception as error:report.update(status='failed',error=f'{type(error).__name__}: {error}')
    finally:
        (output/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps(report,indent=2),flush=True)
    return 0 if report['status']=='completed' else 1


if __name__=='__main__':raise SystemExit(main())
