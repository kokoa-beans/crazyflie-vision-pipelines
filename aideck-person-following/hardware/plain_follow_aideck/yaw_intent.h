#ifndef PLAIN_FOLLOW_YAW_INTENT_H
#define PLAIN_FOLLOW_YAW_INTENT_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
  unsigned x_bin;
  bool visible;
  int yaw_deg_s;
} PfYawIntent;

/* Match the host decoder's first-maximum tie break and 10 deg/s bench cap. */
static inline PfYawIntent pf_yaw_intent(const int32_t tensor[14]) {
  unsigned x_bin = 0;
  for (unsigned i = 1; i < 9; ++i) {
    if (tensor[i] > tensor[x_bin]) x_bin = i;
  }

  bool visible = tensor[9] > 0;
  int yaw_deg_s = 0;
  if (visible && x_bin != 4) yaw_deg_s = x_bin < 4 ? 10 : -10;
  return (PfYawIntent){x_bin, visible, yaw_deg_s};
}

#endif
