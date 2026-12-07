"""Replay API 3/4 height comparisons from local logs using the patched C implementation.

Historical: needs the API 10 (or older) liftoff_pulse.h. API 11 removed the height comparison.

import argparse
from bisect import bisect_right
import ctypes as ct
import json
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory


HISTORY_PERIOD_US = 5_000
FRAME_MAX_AGE_US = 60_000
C_COMPARISON = """
#include "liftoff_pulse.h"

int compare(float onboardZero, float cameraZero, uint32_t count,
            const uint32_t* times, const float* rises, uint32_t index, uint32_t receiptUs,
            uint32_t forwardUs, float cameraHeight, float* cameraRise, float* onboardRise)
{
  liftoffPulse_t pulse = liftoffPulseStart(0, onboardZero, cameraZero);
  for (uint32_t i = 0; i < count; i++) {
    const liftoffHeightSample_t sample = {times[i], rises[i]};
    liftoffRememberHeight(&pulse, sample);
  }
  const liftoffFrame_t frame = {index, receiptUs, cameraHeight};
  // Evaluate the comparison only. The recordings cannot replay clearance or the motor envelope.
  const liftoffHeightSample_t current = {forwardUs, 0.f};
  liftoffCompareFrame(&pulse, &frame, current);
  if (pulse.comparison.frameIndex == UINT32_MAX) {
    return -1;
  }
  *cameraRise = pulse.comparison.cameraRiseM;
  *onboardRise = pulse.comparison.onboardRiseM;
  return pulse.result == liftoffDisagreement;
}
"""


def load_comparison(include_dir, temp_dir):
    source = Path(temp_dir) / 'compare.c'
    library = source.with_suffix('.so')
    source.write_text(C_COMPARISON)
    subprocess.run(['cc', '-std=c11', '-O2', '-Wall', '-Wextra', '-Werror', '-shared', '-fPIC',
                    '-I', str(include_dir), str(source), '-lm', '-o', str(library)], check=True)
    compare = ct.CDLL(str(library)).compare
    compare.argtypes = (ct.c_float, ct.c_float, ct.c_uint32, ct.POINTER(ct.c_uint32),
                        ct.POINTER(ct.c_float), ct.c_uint32, ct.c_uint32, ct.c_uint32,
                        ct.c_float, ct.POINTER(ct.c_float), ct.POINTER(ct.c_float))
    compare.restype = ct.c_int
    return compare


def read_jsonl(path):
    with path.open() as stream:
        return [json.loads(line) for line in stream]


def replay(directory, compare):
    liftoff = json.loads((directory / 'summary.json').read_text())['liftoff']
    request, ack = (liftoff[key] for key in ('request_host_s', 'acknowledged_host_s'))
    acceptance = (request + ack) / 2
    cutoff_us = liftoff['boost_end_elapsed_us']
    cutoff = acceptance + cutoff_us / 1_000_000
    rows = read_jsonl(directory / 'launch_telemetry.jsonl')
    forwarded = [row for row in rows if row['kind'] == 'aruco_sent']
    camera_frames = {row['capture_index']: row for row in read_jsonl(directory / 'camera/frames.jsonl')}
    launch_frame = next(row for row in reversed(forwarded) if row['host_s'] < request)
    camera_zero = launch_frame['xyz_m'][2]
    estimates = [row for row in rows if row['kind'] == 'state' and row['host_s'] <= cutoff]
    samples_us = [round((row['host_s'] - acceptance) * 1_000_000) for row in estimates]

    def interpolate(at_us):
        left = bisect_right(samples_us, at_us) - 1
        if left < 0 or at_us > samples_us[-1]:
            raise ValueError('onboard telemetry does not bracket the requested time')
        height = estimates[left]['stateEstimate.z']
        if at_us == samples_us[left]:
            return height
        fraction = (at_us - samples_us[left]) / (samples_us[left + 1] - samples_us[left])
        return height + fraction * (estimates[left + 1]['stateEstimate.z'] - height)

    onboard_zero = interpolate(0)
    grid_us = range(0, samples_us[-1] + 1, HISTORY_PERIOD_US)
    heights = [interpolate(at_us) - onboard_zero for at_us in grid_us]

    def evaluate(index, receipt_us, compared_us, camera_height):
        # A bracket must come from pre-cutoff telemetry. Never extend the estimates.
        upper_us = -(-receipt_us // HISTORY_PERIOD_US) * HISTORY_PERIOD_US
        end = bisect_right(grid_us, compared_us)
        if not end or upper_us > grid_us[end - 1]:
            return None
        times = (ct.c_uint32 * end)(*grid_us[:end])
        rises = (ct.c_float * end)(*heights[:end])
        camera_rise, onboard_rise = ct.c_float(), ct.c_float()
        result = compare(onboard_zero, camera_zero, end, times, rises, index, receipt_us, compared_us,
                         camera_height, ct.byref(camera_rise), ct.byref(onboard_rise))
        if result < 0:
            return None
        return dict(frame_index=index, receipt_lower_bound_us=receipt_us, compared_us=compared_us,
                    camera_rise_mm=camera_rise.value * 1000, onboard_rise_mm=onboard_rise.value * 1000,
                    absolute_difference_mm=abs(camera_rise.value - onboard_rise.value) * 1000,
                    disagreement=bool(result))

    observed, unbracketed = [], []
    crossing_frame = None
    seen_digests = set()
    for row in forwarded:
        index, sent = row['capture_index'], row['host_s']
        source = camera_frames[index]
        receipt = source['host_payload_received_s']
        if not ack < receipt <= cutoff or not 0 <= sent - receipt < FRAME_MAX_AGE_US / 1_000_000:
            continue
        digest = source.get('jpeg_sha256')
        if digest and digest in seen_digests:
            continue
        if digest:
            seen_digests.add(digest)
        receipt_us = int((receipt - ack) * 1_000_000)
        compared_us = round((sent - acceptance) * 1_000_000)
        if compared_us > cutoff_us:
            if crossing_frame is None:
                crossing_frame = dict(frame_index=index, forwarding_us=compared_us, pair_at_cutoff=evaluate(
                    index, receipt_us, cutoff_us, row['xyz_m'][2]))
            continue
        pair = evaluate(index, receipt_us, compared_us, row['xyz_m'][2])
        if pair is None:
            unbracketed.append(index)
        else:
            observed.append(pair)

    control = max(observed, key=lambda pair: pair['compared_us'])
    injected = evaluate(control['frame_index'], control['receipt_lower_bound_us'], control['compared_us'],
                        camera_zero + control['onboard_rise_mm'] / 1000 + .013)
    return dict(run=directory.name, original_cutoff_us=cutoff_us, camera_launch_height_mm=camera_zero * 1000,
                estimated_onboard_launch_height_mm=onboard_zero * 1000, comparisons=len(observed),
                unbracketed_frames=unbracketed, last_comparison=control,
                largest_difference=max(observed, key=lambda pair: pair['absolute_difference_mm']),
                frames_over_limit=[pair['frame_index'] for pair in observed if pair['disagreement']],
                crossing_frame=crossing_frame, injected_disagreement=injected)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--firmware', type=Path, required=True, help='Bitcraze checkout with the API 5 patch applied')
    parser.add_argument('runs', nargs='+', type=Path)
    args = parser.parse_args()
    with TemporaryDirectory() as temp_dir:
        compare = load_comparison(args.firmware / 'src/modules/interface', temp_dir)
        reports = [replay(run, compare) for run in args.runs]
    print(json.dumps(reports, indent=2))
    return int(any(not report['injected_disagreement']['disagreement'] for report in reports))


if __name__ == '__main__':
    raise SystemExit(main())
