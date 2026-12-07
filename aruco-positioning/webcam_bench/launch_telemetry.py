"""Host-timestamped launch diagnostics. No control or radio operations."""
import json
import struct
from collections import Counter


# The radio allows 26 variable bytes per packet. Keep each group below that
# limit and use slower rates for signals that change less often. Log packets
# share the radio with the ArUco position uplink: with --log-lift the total,
# including the runner's own blocks, is about 257 packets/s, the same as the
# API 10 flights. Add a block only by slowing or removing another.
DIAGNOSTIC_BLOCKS = (
    # Height (mm) and climb rate (mm/s) use the compressed int16 fields so the
    # boost, clearance and blend are all visible at 10 ms in one packet.
    ('liftoff', 10, ('stabilizer.liftPulse', 'stabilizer.liftMode', 'stabilizer.liftCmd', 'stabilizer.thrust',
                     'ctrltarget.z', 'ctrltarget.vz', 'stateEstimateZ.z', 'stateEstimateZ.vz')),
    # Height loop terms. A large, growing VZi means posCtlPid.thrustBase is off.
    ('pid_z', 50, ('posCtl.targetZ', 'posCtl.targetVZ', 'posCtl.Zp', 'posCtl.VZp', 'posCtl.VZi')),
    # X/Y loop terms. targetVX/VY should point back toward the target if the
    # camera axes are correct.
    ('pid_xy', 100, ('posCtl.targetX', 'posCtl.targetY', 'posCtl.targetVX', 'posCtl.targetVY',
                    'posCtl.VXi', 'posCtl.VYi')),
    ('attitude', 50, ('stabilizer.roll', 'stabilizer.pitch', 'controller.roll', 'controller.pitch',
                      'controller.rollRate', 'controller.pitchRate')),
    ('targets', 100, ('ctrltarget.x', 'ctrltarget.y', 'ctrltarget.roll', 'ctrltarget.pitch',
                     'ctrltarget.yaw', 'ctrltarget.mode_x', 'ctrltarget.mode_y', 'ctrltarget.mode_z')),
    ('velocity_gyro', 100, ('stateEstimate.vx', 'stateEstimate.vy', 'gyro.x', 'gyro.y', 'gyro.z', 'acc.z')),
    ('acceleration', 200, ('acc.x', 'acc.y', 'stateEstimate.ax', 'stateEstimate.ay', 'stateEstimate.az', 'baro.asl')),
    ('power', 100, ('motor.m1req', 'motor.m2req', 'motor.m3req', 'motor.m4req', 'pm.vbat', 'pm.state', 'radio.rssi')),
    ('timing', 500, ('stabilizer.rtStab', 'stabilizer.intToOut', 'kalman.rtUpdate', 'crtp.rxRate', 'crtp.txRate')),
)


class LaunchTrace:
    def __init__(self):
        self.rows = []
        self.inventory = {}
        self.parameters = {}
        self.blocks = {}
        self.errors = {}
        self.missing = []

    def configure(self, log_toc, parameter_values):
        elements = {f'{group}.{name}': element for group, entries in log_toc.items()
                    for name, element in entries.items()}
        self.inventory = {field: element.ctype for field, element in elements.items()}
        self.parameters = {f'{group}.{name}': parameter_values[group][name]
                           for group, name in (('stabilizer', 'controller'), ('stabilizer', 'estimator'),
                                               ('locSrv', 'extPosStdDev'), ('posCtlPid', 'thrustBase'),
                                               ('hlCommander', 'liftBoostCmd'), ('hlCommander', 'liftBlendMs'))
                           if name in parameter_values.get(group, {})}
        for name, period, fields in DIAGNOSTIC_BLOCKS:
            supported = tuple(field for field in fields if field in self.inventory)
            self.missing.extend(field for field in fields if field not in self.inventory)
            if name == 'liftoff' and 'stabilizer.liftPulse' not in self.inventory:
                continue
            if sum(struct.calcsize(elements[field].pytype) for field in supported) > 26:
                self.errors[name] = 'The firmware fields exceed the radio packet size.'
            elif supported:
                yield name, period, supported

    def record(self, kind, host_s, **data):
        packed = data.get('kalman.arucoTiming')
        if packed is not None and packed != 0xffffffff:
            data.update(aruco_fused_index=packed & 0xfffff, aruco_receipt_age_ms=(packed >> 20) & 0x3f,
                        aruco_dispatch_to_fusion_ms=packed >> 26)
        self.rows.append(dict(kind=kind, host_s=host_s, **data))

    def save(self, output, report):
        path = output / 'launch_telemetry.jsonl'
        takeoff = report.get('takeoff_host_s')
        rows = sorted(self.rows, key=lambda row: row['host_s'])
        with path.open('x') as log:
            for row in rows:
                offset = row['host_s'] - takeoff if takeoff is not None else None
                log.write(json.dumps(dict(row, seconds_from_takeoff=offset)) + '\n')
        inventory_path = output / 'telemetry_inventory.json'
        counts = dict(Counter(row['kind'] for row in rows))
        rejected = dict(Counter(row['reason'] for row in rows if row['kind'] == 'aruco_rejected'))
        inventory_path.write_text(json.dumps(dict(available_fields=self.inventory, blocks=self.blocks, samples=counts,
                                                   missing_fields=self.missing, block_errors=self.errors,
                                                   parameters=self.parameters), indent=2) + '\n')
        report['launch_telemetry'] = dict(path=path.name, rows=len(rows), inventory=inventory_path.name,
                                          samples_by_kind=counts, aruco_rejected_by_reason=rejected,
                                          block_errors=self.errors)
