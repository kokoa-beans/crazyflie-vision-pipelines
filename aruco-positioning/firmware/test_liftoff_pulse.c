#include <assert.h>
#include <math.h>

#include "liftoff_pulse.h"

int main(void)
{
  const uint64_t started = 600000;
  const liftoffPulse_t requested = {.requestedAtUs = started, .pending = true};

  liftoffPulse_t pulse = {0};
  assert(!liftoffPulseUpdate(&pulse, started, 0.f, 0.f, true, true));

  pulse = requested;
  assert(!liftoffPulseUpdate(&pulse, started, 0.f, 0.f, true, false));
  assert(pulse.pending);
  assert(liftoffPulseUpdate(&pulse, started + 10000, 0.f, 0.f, true, true));
  // The deadline is measured from the request, including the wait for the first position setpoint.
  assert(liftoffPulseUpdate(&pulse, started + 99999, 0.f, 0.f, true, true));
  assert(!liftoffPulseUpdate(&pulse, started + 100000, 0.f, 0.f, true, true));
  assert(!pulse.pending);

  pulse = requested;
  assert(liftoffPulseUpdate(&pulse, started + 20000, 0.01f, 0.2f, true, true));
  assert(!liftoffPulseUpdate(&pulse, started + 30000, LIFTOFF_CLEARANCE_M, 0.2f, true, true));
  assert(!liftoffPulseUpdate(&pulse, started + 40000, 0.01f, 0.2f, true, true));

  pulse = requested;
  assert(!liftoffPulseUpdate(&pulse, started, 0.f, LIFTOFF_MAX_UPWARD_SPEED_M_S, true, true));
  assert(!pulse.pending);

  pulse = requested;
  assert(!liftoffPulseUpdate(&pulse, started, NAN, 0.f, true, true));
  assert(!pulse.pending);

  pulse = requested;
  assert(liftoffPulseUpdate(&pulse, started + 1000, 0.f, 0.f, true, true));
  assert(!liftoffPulseUpdate(&pulse, started + 2000, 0.f, 0.f, false, true));
  assert(!liftoffPulseUpdate(&pulse, started + 3000, 0.f, 0.f, true, true));

  pulse = requested;
  assert(liftoffPulseUpdate(&pulse, started + 1000, 0.f, 0.f, true, true));
  assert(!liftoffPulseUpdate(&pulse, started + 2000, 0.f, 0.f, true, false));
  assert(!liftoffPulseUpdate(&pulse, started + 3000, 0.f, 0.f, true, true));

  assert(liftoffPoseInBounds(0.04f, -0.04f, 10.f, -10.f));
  assert(!liftoffPoseInBounds(0.05f, 0.f, 0.f, 0.f));
  assert(!liftoffPoseInBounds(0.f, 0.f, 0.f, 11.f));
  assert(!liftoffPoseInBounds(0.f, 0.f, NAN, 0.f));
  return 0;
}
