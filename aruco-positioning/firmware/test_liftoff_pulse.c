#include <assert.h>
#include <math.h>
#include <stddef.h>

#include "liftoff_pulse.h"

static const uint64_t accepted = UINT64_C(123000000);

static bool update(liftoffPulse_t* pulse, uint32_t elapsed, float rise, const liftoffFrame_t* frame)
{
  return liftoffPulseUpdate(pulse, accepted + elapsed, rise, 0.f, true, true, frame);
}

static uint32_t sendStationaryFrames(liftoffPulse_t* pulse, uint32_t lastSampleUs)
{
  uint32_t index = 0;
  for (uint32_t elapsed = 30000; elapsed <= lastSampleUs; elapsed += 30000) {
    const liftoffFrame_t frame = {++index, elapsed - 5000, 0.f};
    assert(update(pulse, elapsed, 0.f, &frame));
  }
  return index;
}

int main(void)
{
  liftoffPulse_t pulse = {0};
  assert(!update(&pulse, 0, 0.f, NULL));

  pulse = liftoffPulseStart(accepted, 0.f);
  assert(!liftoffPulseUpdate(&pulse, accepted + 1000, 0.f, 0.f, true, false, NULL));
  assert(update(&pulse, 3000, 0.f, NULL));
  assert(pulse.startUs == 3000);

  liftoffFrame_t sample = {10, 20000, 0.012f};
  assert(update(&pulse, 30000, 0.012f, &sample));
  assert(update(&pulse, 31000, 0.012f, &sample));  // Duplicate.
  sample = (liftoffFrame_t){12, 40000, 0.013f};  // Skipped frame resets the run.
  assert(update(&pulse, 50000, 0.013f, &sample));
  sample = (liftoffFrame_t){13, 55000, 0.014f};
  assert(!update(&pulse, 60000, 0.014f, &sample));
  assert(pulse.result == liftoffConfirmed && pulse.confirmedUs == 60000 && pulse.endUs == 60000);
  assert(!update(&pulse, 61000, 0.011f, NULL));

  pulse = liftoffPulseStart(accepted, 0.f);
  assert(update(&pulse, 1000, 0.f, NULL));
  sample = (liftoffFrame_t){20, 10000, 0.011f};
  assert(update(&pulse, 70000, 0.011f, &sample));  // Stale. It cannot renew tracking.
  assert(!update(&pulse, LIFTOFF_TRACKING_LIMIT_US, 0.011f, NULL));
  assert(pulse.result == liftoffTrackingLost && pulse.confirmedUs == LIFTOFF_TIME_UNSET);
  assert(!update(&pulse, LIFTOFF_TRACKING_LIMIT_US + 1000, 0.011f, &sample));

  pulse = liftoffPulseStart(accepted, 0.f);
  assert(update(&pulse, 1000, 0.f, NULL));
  uint32_t index = sendStationaryFrames(&pulse, 450000);
  sample = (liftoffFrame_t){++index, 470000, 0.011f};
  assert(update(&pulse, 480000, 0.011f, &sample));
  assert(update(&pulse, LIFTOFF_PULSE_LIMIT_US - 1, 0.011f, NULL));
  sample = (liftoffFrame_t){++index, 490000, 0.011f};
  assert(!update(&pulse, LIFTOFF_PULSE_LIMIT_US, 0.011f, &sample));
  assert(pulse.result == liftoffDeadline && pulse.endUs == LIFTOFF_PULSE_LIMIT_US);
  assert(pulse.confirmedUs == LIFTOFF_TIME_UNSET);

  pulse = liftoffPulseStart(accepted, 0.f);
  assert(update(&pulse, 1000, 0.f, NULL));
  index = sendStationaryFrames(&pulse, 420000);
  sample = (liftoffFrame_t){++index, 445000, 0.011f};
  assert(update(&pulse, 450000, 0.011f, &sample));
  sample = (liftoffFrame_t){++index, 475000, 0.011f};
  assert(!update(&pulse, 480000, 0.011f, &sample));
  assert(pulse.result == liftoffConfirmed && pulse.endUs == 480000);

  pulse = liftoffPulseStart(accepted, 0.f);
  assert(update(&pulse, 1000, 0.f, NULL));
  sendStationaryFrames(&pulse, 300000);
  assert(update(&pulse, 300000 + LIFTOFF_TRACKING_LIMIT_US - 1, 0.f, NULL));
  assert(!update(&pulse, 300000 + LIFTOFF_TRACKING_LIMIT_US, 0.f, NULL));
  assert(pulse.result == liftoffTrackingLost);

  pulse = liftoffPulseStart(accepted, 0.f);
  sample = (liftoffFrame_t){42, 25000, 0.030f};
  assert(!update(&pulse, 30000, 0.f, &sample));
  assert(pulse.result == liftoffDisagreement);

  pulse = liftoffPulseStart(accepted, 0.f);
  sample = (liftoffFrame_t){43, 25000, NAN};
  assert(!update(&pulse, 30000, 0.f, &sample));
  assert(pulse.result == liftoffTrackingLost);

  pulse = liftoffPulseStart(accepted, 0.f);
  assert(update(&pulse, 2000, 0.02f, NULL));
  assert(update(&pulse, 3000, 0.049f, NULL));
  assert(!update(&pulse, 4000, 0.05f, NULL));
  assert(pulse.result == liftoffEnvelope);

  pulse = liftoffPulseStart(accepted, 0.f);
  assert(update(&pulse, 1000, 0.f, NULL));
  sample = (liftoffFrame_t){50, 20000, 0.013f};
  assert(update(&pulse, 30000, 0.023f, &sample));
  sample = (liftoffFrame_t){51, 50000, 0.023f};
  assert(!update(&pulse, 60000, 0.032f, &sample));
  assert(pulse.result == liftoffConfirmed && pulse.confirmedUs == 60000);

  pulse = liftoffPulseStart(accepted, 0.f);
  assert(!liftoffPulseUpdate(&pulse, accepted + 2000, 0.f, LIFTOFF_MAX_UPWARD_SPEED_M_S,
                             true, true, NULL));
  assert(pulse.result == liftoffEnvelope);
  pulse = liftoffPulseStart(accepted, 0.f);
  assert(!update(&pulse, 2000, NAN, NULL));
  assert(pulse.result == liftoffEnvelope);

  assert(liftoffPoseInBounds(0.04f, -0.04f, 10.f, -10.f));
  assert(!liftoffPoseInBounds(0.05f, 0.f, 0.f, 0.f));
  assert(!liftoffPoseInBounds(0.f, 0.f, 11.f, 0.f));
  assert(!liftoffPoseInBounds(0.f, 0.f, NAN, 0.f));
}
