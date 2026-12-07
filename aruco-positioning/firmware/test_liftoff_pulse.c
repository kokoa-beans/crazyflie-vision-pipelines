#include <assert.h>
#include <math.h>
#include <stddef.h>

#include "liftoff_pulse.h"

static const uint64_t accepted = UINT64_C(123000000);

static bool update(liftoffPulse_t* pulse, uint32_t elapsed, float height, const liftoffFrame_t* frame)
{
  return liftoffPulseUpdate(pulse, accepted + elapsed, height, 0.f, true, true, frame);
}

static uint32_t sendStationaryFrames(liftoffPulse_t* pulse, uint32_t lastSampleUs)
{
  uint32_t index = 0;
  for (uint32_t elapsed = 5000; elapsed <= lastSampleUs; elapsed += 5000) {
    if (elapsed % 30000 == 0) {
      const liftoffFrame_t frame = {++index, elapsed - 5000, 0.f};
      assert(update(pulse, elapsed, 0.f, &frame));
    } else {
      assert(update(pulse, elapsed, 0.f, NULL));
    }
  }
  return index;
}

static void recordSamples(liftoffPulse_t* pulse, uint32_t firstUs, uint32_t lastUs, float height)
{
  for (uint32_t elapsed = firstUs; elapsed <= lastUs; elapsed += 5000) {
    assert(update(pulse, elapsed, height, NULL));
  }
}

static void testHandoff(void)
{
  // Approximate the API 5 run's height and speed at its recorded clearance.
  const uint32_t clearanceUs = 461759;
  const float heightM = 0.038f;
  const float speedM_s = 0.358f;
  const float targetM = 0.08f;
  liftoffHandoff_t handoff = liftoffHandoffStart(clearanceUs, heightM, speedM_s, -0.002f, targetM, 2.5f);
  float height, speed;
  liftoffHandoffReference(&handoff, 0.f, &height, &speed);
  assert(height == heightM && speed == speedM_s);
  float lastHeight = height;
  for (unsigned ms = 1; ms <= 2100; ms++) {
    liftoffHandoffReference(&handoff, ms * .001f, &height, &speed);
    assert(height >= lastHeight - 1e-7f && height <= targetM + 1e-7f);
    assert(speed >= 0.f && speed <= speedM_s);
    lastHeight = height;
  }
  assert(fabsf(height - targetM) < 1e-7f && speed == 0.f);

  // The physical envelope and invalid camera observation still cut during taper.
  liftoffPulse_t pulse = liftoffPulseStart(accepted, 0.f, 0.f);
  pulse.result = liftoffTapering;
  pulse.lastFrameUs = 450000;
  assert(!update(&pulse, 460000, LIFTOFF_MAX_RISE_M, NULL));
  assert(pulse.result == liftoffEnvelope);
  pulse.result = liftoffTapering;
  const liftoffFrame_t invalid = {90, 449000, NAN};
  assert(!update(&pulse, 460000, .03f, &invalid));
  assert(pulse.result == liftoffTrackingLost);

  // Even when moving down or starting above the target, the reference first
  // matches the measured motion, brakes inside the available height, then settles.
  handoff = liftoffHandoffStart(clearanceUs, .012f, -.08f, 0.f, .08f, 2.5f);
  liftoffHandoffReference(&handoff, 0.f, &height, &speed);
  assert(height == .012f && speed == -.08f);
  liftoffHandoffReference(&handoff, handoff.brakingSeconds, &height, &speed);
  assert(height > 0.f && speed == 0.f);
  handoff = liftoffHandoffStart(clearanceUs, .081f, .28f, .04f, .08f, 2.5f);
  liftoffHandoffReference(&handoff, 0.f, &height, &speed);
  assert(height == .081f && speed == .28f);
  liftoffHandoffReference(&handoff, handoff.brakingSeconds, &height, &speed);
  assert(height < .09f && speed == 0.f);
  liftoffHandoffReference(&handoff, 2.5f, &height, &speed);
  assert(height == .08f && speed == 0.f);
}

static void testCollectiveRamp(void)
{
  const float trim = 36000.f;
  const uint32_t clearanceUs = 471000;  // Approximate the API 6 powered run.
  liftoffPulse_t pulse = liftoffPulseStart(accepted, 0.f, 0.f);
  float collective = liftoffBoostCollective(&pulse, 358000, .02f, .2f, trim);
  assert(collective == LIFTOFF_FULL_COLLECTIVE);  // Rise without agreeing camera input.
  pulse.haveFrame = true;
  collective = liftoffBoostCollective(&pulse, 359000, .009f, .2f, trim);
  assert(collective == LIFTOFF_FULL_COLLECTIVE);  // A stationary bench never begins the ramp.
  for (uint32_t us = 360000; us < clearanceUs; us += 1000) {
    const float last = collective;
    collective = liftoffBoostCollective(&pulse, us, .025f, .29f, trim);
    assert(collective >= trim && collective <= last && last - collective <= 240.f);
  }
  assert(pulse.result == liftoffPending && collective == trim);
  pulse.result = liftoffTapering;
  pulse.confirmedUs = clearanceUs;
  assert(liftoffHandoffOutput(&pulse, clearanceUs, trim, false, 25000.f, &collective));
  assert(collective == trim);  // Wait at trim for the rebased PID reference.
  assert(liftoffHandoffOutput(&pulse, 480000, trim, true, 35600.f, &collective));
  assert(collective == 35760.f);  // A missed iteration cannot turn into a larger step.
  assert(!liftoffHandoffOutput(&pulse, 481000, trim, true, 35600.f, &collective));
  assert(pulse.result == liftoffConfirmed && pulse.confirmedUs == clearanceUs && pulse.endUs == 481000);
  assert(collective == 35600.f);

  // Positive feedback error is rate-limited too. If feedback is lost once
  // acquired, the firmware must not resume the pre-clearance ramp.
  pulse.result = liftoffTapering;
  assert(liftoffHandoffOutput(&pulse, 482000, trim, true, 37000.f, &collective));
  assert(collective == 35840.f);
  assert(!liftoffHandoffOutput(&pulse, 483000, trim, false, 0.f, &collective));
  assert(pulse.result == liftoffEnvelope);

  // A late ramp can fail at the deadline, with no excess slew or extra boost.
  pulse = liftoffPulseStart(accepted, 0.f, 0.f);
  pulse.result = liftoffTapering;
  assert(liftoffHandoffOutput(&pulse, 495000, trim, true, 35600.f, &collective));
  assert(!liftoffHandoffOutput(&pulse, 500000, trim, true, 35600.f, &collective));
  assert(pulse.result == liftoffDeadline && pulse.endUs == LIFTOFF_PULSE_LIMIT_US);
  assert(collective == 59760.f);
}

static void testTrimSupport(void)
{
  const uint32_t releaseUs = 448000;
  const float trim = 36000.f;
  const float target = .08f;
  liftoffPulse_t pulse = liftoffPulseStart(accepted, 0.f, 0.f);
  pulse.result = liftoffTapering;
  pulse.collective = trim;
  pulse.collectiveUs = releaseUs - 1000;
  float collective = 0.f;
  assert(!liftoffTrimOutput(&pulse, releaseUs - 1000, true, .032f, .26f, target, trim, 35945.f, &collective));
  assert(!liftoffHandoffOutput(&pulse, releaseUs, trim, true, 35945.f, &collective));
  assert(pulse.result == liftoffConfirmed && collective == 35945.f);
  const liftoffPulse_t afterRelease = pulse;

  // Near trim, the floor descends by 10 units per 1 ms climb iteration.
  // A delayed iteration applies at most one normal step.
  assert(liftoffTrimOutput(&pulse, releaseUs + 5000, true, .035f, .20f, target, trim, 34000.f, &collective));
  assert(collective == 35935.f);
  for (uint32_t deltaUs = 6000; deltaUs <= 105000; deltaUs += 1000) {
    assert(liftoffTrimOutput(&pulse, releaseUs + deltaUs, true, .048f, .08f, target, trim, 34307.f, &collective));
  }
  assert(collective == 34935.f);
  assert(liftoffTrimOutput(&pulse, releaseUs + 106000, true, .048f, -.05f, target, trim, 34307.f, &collective));
  assert(collective == 34935.f);
  assert(!liftoffTrimOutput(&pulse, releaseUs + 107000, true, .048f, -.05f, target, trim, 42000.f, &collective));
  assert(collective == 42000.f);

  // The contribution fades to zero even during a persistent descent.
  assert(liftoffTrimOutput(&pulse, releaseUs + LIFTOFF_TRIM_END_US - 50000, true,
                          .03f, -.05f, target, trim, 34000.f, &collective));
  assert(collective == 34467.5f);
  assert(!liftoffTrimOutput(&pulse, releaseUs + LIFTOFF_TRIM_END_US, true,
                           .03f, -.05f, target, trim, 34000.f, &collective));
  assert(pulse.trimFinished);

  pulse = afterRelease;
  assert(liftoffTrimOutput(&pulse, releaseUs + 1000, true, .07f, 0.f, target, trim, 32000.f, &collective));
  assert(fabsf(collective - 33972.5f) < .01f);
  assert(!liftoffTrimOutput(&pulse, releaseUs + 2000, true, .067f, .12f, target, trim, 32000.f, &collective));
  assert(!liftoffTrimOutput(&pulse, releaseUs + 3000, true, .03f, -.05f, target, trim, 32000.f, &collective));
  assert(pulse.trimFinished);  // A climb projected into the target ends support for this launch.

  pulse = afterRelease;
  assert(!liftoffTrimOutput(&pulse, releaseUs + 1000, false, .032f, .04f, target, trim, 32000.f, &collective));
  assert(pulse.trimFinished);  // Lost tracking, supervisor permission, or trajectory ownership.
}

int main(void)
{
  testHandoff();
  testCollectiveRamp();
  testTrimSupport();
  liftoffPulse_t pulse = {0};
  assert(!update(&pulse, 0, 0.f, NULL));

  pulse = liftoffPulseStart(accepted, 0.f, 0.f);
  assert(!liftoffPulseUpdate(&pulse, accepted + 1000, 0.f, 0.f, true, false, NULL));
  assert(update(&pulse, 3000, 0.f, NULL));
  assert(pulse.startUs == 3000);

  recordSamples(&pulse, 5000, 25000, 0.012f);
  liftoffFrame_t sample = {10, 20000, 0.012f};
  assert(update(&pulse, 30000, 0.012f, &sample));
  assert(update(&pulse, 31000, 0.012f, &sample));  // Duplicate.
  sample = (liftoffFrame_t){12, 40000, 0.013f};  // Skipped frame resets the run.
  recordSamples(&pulse, 35000, 45000, 0.013f);
  assert(update(&pulse, 50000, 0.013f, &sample));
  sample = (liftoffFrame_t){13, 55000, 0.014f};
  assert(update(&pulse, 55000, 0.014f, NULL));
  assert(!update(&pulse, 60000, 0.014f, &sample));
  assert(pulse.result == liftoffTapering && pulse.confirmedUs == 60000 && pulse.endUs == LIFTOFF_TIME_UNSET);
  assert(!update(&pulse, 61000, 0.011f, NULL));

  pulse = liftoffPulseStart(accepted, 0.f, 0.f);
  assert(update(&pulse, 1000, 0.f, NULL));
  sample = (liftoffFrame_t){20, 10000, 0.011f};
  assert(update(&pulse, 70000, 0.011f, &sample));  // Stale. It cannot renew tracking.
  assert(!update(&pulse, LIFTOFF_TRACKING_LIMIT_US, 0.011f, NULL));
  assert(pulse.result == liftoffTrackingLost && pulse.confirmedUs == LIFTOFF_TIME_UNSET);
  assert(!update(&pulse, LIFTOFF_TRACKING_LIMIT_US + 1000, 0.011f, &sample));

  pulse = liftoffPulseStart(accepted, 0.f, 0.f);
  assert(update(&pulse, 1000, 0.f, NULL));
  uint32_t index = sendStationaryFrames(&pulse, 450000);
  sample = (liftoffFrame_t){++index, 470000, 0.011f};
  recordSamples(&pulse, 455000, 475000, 0.011f);
  assert(update(&pulse, 480000, 0.011f, &sample));
  assert(update(&pulse, LIFTOFF_PULSE_LIMIT_US - 1, 0.011f, NULL));
  sample = (liftoffFrame_t){++index, 490000, 0.011f};
  assert(!update(&pulse, LIFTOFF_PULSE_LIMIT_US, 0.011f, &sample));
  assert(pulse.result == liftoffDeadline && pulse.endUs == LIFTOFF_PULSE_LIMIT_US);
  assert(pulse.confirmedUs == LIFTOFF_TIME_UNSET);

  pulse = liftoffPulseStart(accepted, 0.f, 0.f);
  assert(update(&pulse, 1000, 0.f, NULL));
  index = sendStationaryFrames(&pulse, 420000);
  sample = (liftoffFrame_t){++index, 445000, 0.011f};
  recordSamples(&pulse, 425000, 445000, 0.011f);
  assert(update(&pulse, 450000, 0.011f, &sample));
  sample = (liftoffFrame_t){++index, 475000, 0.011f};
  recordSamples(&pulse, 455000, 475000, 0.011f);
  assert(!update(&pulse, 480000, 0.011f, &sample));
  assert(pulse.result == liftoffTapering && pulse.confirmedUs == 480000);

  pulse = liftoffPulseStart(accepted, 0.f, 0.f);
  assert(update(&pulse, 1000, 0.f, NULL));
  sendStationaryFrames(&pulse, 300000);
  assert(update(&pulse, 300000 + LIFTOFF_TRACKING_LIMIT_US - 1, 0.f, NULL));
  assert(!update(&pulse, 300000 + LIFTOFF_TRACKING_LIMIT_US, 0.f, NULL));
  assert(pulse.result == liftoffTrackingLost);

  pulse = liftoffPulseStart(accepted, 0.008f, -0.003f);
  recordSamples(&pulse, 5000, 25000, 0.008f);
  sample = (liftoffFrame_t){42, 25000, 0.010f};  // 13 mm vs 0 mm.
  assert(!update(&pulse, 30000, 0.008f, &sample));
  assert(pulse.result == liftoffDisagreement);
  assert(pulse.comparison.frameIndex == 42 && pulse.comparison.comparedAtUs == pulse.endUs);
  assert(pulse.comparison.frameAgeUs == 5000 && pulse.comparison.onboardRiseM == 0.f);
  assert(fabsf(pulse.comparison.cameraRiseM - 0.013f) < 1e-6f);

  pulse = liftoffPulseStart(accepted, 0.f, 0.f);
  sample = (liftoffFrame_t){43, 25000, NAN};
  assert(!update(&pulse, 30000, 0.f, &sample));
  assert(pulse.result == liftoffTrackingLost);

  pulse = liftoffPulseStart(accepted, 0.f, 0.f);
  assert(update(&pulse, 2000, 0.02f, NULL));
  assert(update(&pulse, 3000, 0.049f, NULL));
  assert(!update(&pulse, 4000, 0.05f, NULL));
  assert(pulse.result == liftoffEnvelope);

  // Separate launch zeros and delayed frames. The first comparison interpolates
  // a 12 mm rise even though the current estimate has already risen over 25 mm.
  pulse = liftoffPulseStart(accepted, 0.010f, 0.004f);
  recordSamples(&pulse, 5000, 20000, 0.021f);
  assert(update(&pulse, 25000, 0.023f, NULL));
  recordSamples(&pulse, 30000, 45000, 0.030f);
  sample = (liftoffFrame_t){50, 22500, 0.016f};
  assert(update(&pulse, 50000, 0.036f, &sample));
  assert(pulse.consecutive == 1 && pulse.comparison.frameAgeUs == 27500);
  assert(fabsf(pulse.comparison.onboardRiseM - 0.012f) < 1e-6f);
  assert(fabsf(pulse.comparison.cameraRiseM - 0.012f) < 1e-6f);
  recordSamples(&pulse, 55000, 65000, 0.039f);
  sample = (liftoffFrame_t){51, 50000, 0.030f};
  assert(!update(&pulse, 70000, 0.040f, &sample));
  assert(pulse.result == liftoffTapering && pulse.confirmedUs == 70000);

  // Current and camera rise do not qualify when matched onboard rise is below clearance.
  pulse = liftoffPulseStart(accepted, 0.f, 0.f);
  recordSamples(&pulse, 5000, 20000, 0.004f);
  sample = (liftoffFrame_t){52, 20000, 0.011f};
  assert(update(&pulse, 25000, 0.011f, &sample));
  assert(pulse.consecutive == 0 && pulse.lastFrameUs == 25000);

  // A fresh receipt inside a history gap neither produces operands nor renews tracking.
  pulse = liftoffPulseStart(accepted, 0.f, 0.f);
  sample = (liftoffFrame_t){53, 15000, 0.012f};
  assert(update(&pulse, 30000, 0.011f, &sample));
  assert(pulse.comparison.frameIndex == UINT32_MAX && pulse.lastFrameUs == 0);
  assert(!update(&pulse, LIFTOFF_TRACKING_LIMIT_US, 0.011f, NULL));
  assert(pulse.result == liftoffTrackingLost);

  pulse = liftoffPulseStart(accepted, 0.f, 0.f);
  assert(!liftoffPulseUpdate(&pulse, accepted + 2000, 0.f, LIFTOFF_MAX_UPWARD_SPEED_M_S,
                             true, true, NULL));
  assert(pulse.result == liftoffEnvelope);
  pulse = liftoffPulseStart(accepted, 0.f, 0.f);
  assert(!update(&pulse, 2000, NAN, NULL));
  assert(pulse.result == liftoffEnvelope);

  assert(liftoffPoseInBounds(0.04f, -0.04f, 10.f, -10.f));
  assert(!liftoffPoseInBounds(0.05f, 0.f, 0.f, 0.f));
  assert(!liftoffPoseInBounds(0.f, 0.f, 11.f, 0.f));
  assert(!liftoffPoseInBounds(0.f, 0.f, NAN, 0.f));
}
