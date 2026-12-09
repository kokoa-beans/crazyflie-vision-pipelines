// Desktop checks for the API 11+ liftoff boost logic in liftoff_pulse.h.
// Build against a patched firmware checkout, for example:
//   gcc -std=c11 -Wall -Wextra -Werror -fsanitize=undefined -fno-sanitize-recover
//       -I FIRMWARE/src/modules/interface firmware/test_liftoff_pulse.c -lm -o test_liftoff_pulse
#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "liftoff_pulse.h"

static const uint64_t accepted = UINT64_C(123000000);

static bool step(liftoffPulse_t* pulse, uint32_t elapsedUs, float heightM, float speedM_s)
{
  return liftoffPulseUpdate(pulse, accepted + elapsedUs, heightM, speedM_s, 1.f, -3.f, true, true, true);
}

static void testBoostUntilClearance(void)
{
  liftoffPulse_t pulse = liftoffPulseStart(accepted, -0.002f);
  // Stationary on the pad: the boost keeps running.
  for (uint32_t us = 0; us < 300000; us += 1000) {
    assert(step(&pulse, us, -0.002f, 0.f));
  }
  assert(pulse.startUs == 0 && pulse.result == liftoffBoosting);
  // 1 cm of rise while still climbing confirms clearance and ends the boost.
  assert(step(&pulse, 300000, 0.007f, 0.2f));
  assert(!step(&pulse, 301000, 0.0085f, 0.2f));
  assert(pulse.result == liftoffConfirmed && pulse.confirmedUs == 301000 && pulse.endUs == 301000);
  assert(!liftoffFailed(pulse.result) && !liftoffIsActive(pulse.result));
  // Later iterations never restart the boost.
  assert(!step(&pulse, 302000, 0.01f, 0.2f) && pulse.confirmedUs == 301000);
}

static void testClearanceRules(void)
{
  // A small rise without upward motion is not enough.
  assert(!liftoffClearanceReached(0.012f, 0.f));
  assert(liftoffClearanceReached(0.010f, 0.05f));
  // A clear rise ends the boost even if the speed estimate disagrees.
  assert(liftoffClearanceReached(0.025f, -0.1f));
  // Fast upward motion only counts once the aircraft is above the pad.
  assert(!liftoffClearanceReached(0.004f, 0.6f));
  assert(liftoffClearanceReached(0.005f, 0.4f));
}

static void testWaitsForController(void)
{
  liftoffPulse_t pulse = liftoffPulseStart(accepted, 0.f);
  assert(!liftoffPulseUpdate(&pulse, accepted + 1000, 0.f, 0.f, 0.f, 0.f, true, true, false));
  assert(pulse.result == liftoffBoosting && pulse.startUs == LIFTOFF_TIME_UNSET);
  assert(liftoffPulseUpdate(&pulse, accepted + 9000, 0.f, 0.f, 0.f, 0.f, true, true, true));
  assert(pulse.startUs == 9000);
  // The first boost iteration never confirms clearance, even with a rise.
  liftoffPulse_t immediate = liftoffPulseStart(accepted, 0.f);
  assert(step(&immediate, 0, 0.05f, 0.5f));
  // Losing the PID output mid-boost aborts.
  assert(!liftoffPulseUpdate(&pulse, accepted + 10000, 0.f, 0.f, 0.f, 0.f, true, true, false));
  assert(pulse.result == liftoffEnvelope && liftoffFailed(pulse.result) && pulse.endUs == 10000);
}

static void testDeadline(void)
{
  liftoffPulse_t pulse = liftoffPulseStart(accepted, 0.f);
  assert(step(&pulse, 0, 0.f, 0.f));
  assert(step(&pulse, LIFTOFF_PULSE_LIMIT_US - 1, 0.f, 0.f));
  // The deadline wins even if clearance would be reached in the same iteration.
  assert(!step(&pulse, LIFTOFF_PULSE_LIMIT_US, 0.05f, 0.5f));
  assert(pulse.result == liftoffDeadline && pulse.endUs == LIFTOFF_PULSE_LIMIT_US);
  assert(pulse.confirmedUs == LIFTOFF_TIME_UNSET && liftoffFailed(pulse.result));
}

static void testAborts(void)
{
  liftoffPulse_t tilt = liftoffPulseStart(accepted, 0.f);
  assert(step(&tilt, 0, 0.f, 0.f));
  assert(!liftoffPulseUpdate(&tilt, accepted + 5000, 0.f, 0.f, 0.f, 20.5f, true, true, true));
  assert(tilt.result == liftoffEnvelope);

  liftoffPulse_t stale = liftoffPulseStart(accepted, 0.f);
  assert(step(&stale, 0, 0.f, 0.f));
  assert(!liftoffPulseUpdate(&stale, accepted + 5000, 0.f, 0.f, 0.f, 0.f, true, false, true));
  assert(stale.result == liftoffTrackingLost && stale.endUs == 5000);

  liftoffPulse_t blocked = liftoffPulseStart(accepted, 0.f);
  assert(!liftoffPulseUpdate(&blocked, accepted, 0.f, 0.f, 0.f, 0.f, false, true, true));
  assert(blocked.result == liftoffEnvelope);

  liftoffPulse_t sinking = liftoffPulseStart(accepted, 0.f);
  assert(step(&sinking, 0, 0.f, 0.f));
  assert(!step(&sinking, 1000, -0.031f, 0.f) && sinking.result == liftoffEnvelope);

  liftoffPulse_t invalid = liftoffPulseStart(accepted, 0.f);
  assert(!step(&invalid, 0, NAN, 0.f) && invalid.result == liftoffEnvelope);
  liftoffPulse_t invalidSpeed = liftoffPulseStart(accepted, 0.f);
  assert(!step(&invalidSpeed, 0, 0.f, INFINITY) && invalidSpeed.result == liftoffEnvelope);

  // Stale camera data takes lower priority than the deadline.
  liftoffPulse_t late = liftoffPulseStart(accepted, 0.f);
  assert(!liftoffPulseUpdate(&late, accepted + LIFTOFF_PULSE_LIMIT_US, 0.f, 0.f, 0.f, 0.f, true, false, true));
  assert(late.result == liftoffDeadline);
}

static void testFinishedPulseIsInert(void)
{
  liftoffPulse_t pulse = liftoffPulseStart(accepted, 0.f);
  liftoffPulseFinish(&pulse, liftoffInterrupted, 2000);
  assert(liftoffFailed(pulse.result) && pulse.endUs == 2000 && pulse.confirmedUs == LIFTOFF_TIME_UNSET);
  assert(!step(&pulse, 3000, 0.f, 0.f) && pulse.result == liftoffInterrupted && pulse.endUs == 2000);
  liftoffPulse_t idle = {.result = liftoffIdle};
  assert(!liftoffIsActive(idle.result) && !liftoffFailed(idle.result));
}

static void testBlend(void)
{
  assert(liftoffBlendCollective(60000.f, 46000.f, 0, 100000) == 60000.f);
  assert(fabsf(liftoffBlendCollective(60000.f, 46000.f, 50000, 100000) - 53000.f) < 1e-3f);
  assert(liftoffBlendCollective(60000.f, 46000.f, 100000, 100000) == 46000.f);
  assert(liftoffBlendCollective(60000.f, 46000.f, 0, 0) == 46000.f);
  // The blend follows a changing PID command.
  assert(fabsf(liftoffBlendCollective(60000.f, 40000.f, 25000, 100000) - 55000.f) < 1e-3f);
}

static void testRebase(void)
{
  assert(fabsf(liftoffRebaseDuration(2.5f, 450000) - 2.05f) < 1e-5f);
  assert(liftoffRebaseDuration(2.5f, 2000000) == LIFTOFF_MIN_REBASE_S);
  assert(liftoffRebaseDuration(1.5f, 0) == 1.5f);
  assert(liftoffRebaseSpeed(0.3f) == 0.3f);
  assert(liftoffRebaseSpeed(0.9f) == LIFTOFF_MAX_REBASE_SPEED_M_S);
  assert(liftoffRebaseSpeed(-0.2f) == 0.f);
  assert(liftoffRebaseSpeed(NAN) == 0.f);
}

static void testParameterClamps(void)
{
  assert(liftoffClampBoost(60000) == 60000);
  assert(liftoffClampBoost(65535) == LIFTOFF_MAX_BOOST_COLLECTIVE);
  assert(liftoffClampBoost(0) == LIFTOFF_MIN_BOOST_COLLECTIVE);
  assert(liftoffClampBlendMs(100) == 100);
  assert(liftoffClampBlendMs(0) == 0);
  assert(liftoffClampBlendMs(5000) == LIFTOFF_MAX_BLEND_MS);
}

int main(void)
{
  testBoostUntilClearance();
  testClearanceRules();
  testWaitsForController();
  testDeadline();
  testAborts();
  testFinishedPulseIsInert();
  testBlend();
  testRebase();
  testParameterClamps();
  printf("liftoff_pulse API %d: all checks passed\n", LIFTOFF_API_VERSION);
  return 0;
}
