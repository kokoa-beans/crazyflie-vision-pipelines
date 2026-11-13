/* Center crop and separable bilinear resize matching Pillow's uint8 path. */
#pragma once
#include <stdint.h>
#include "resize_coeffs.h"

#define PF_WIDTH 324u
#define PF_HEIGHT 244u
#define PF_RAW_BYTES (PF_WIDTH * PF_HEIGHT)
#define PF_INPUT_BYTES 16384u

/* scratch follows the raw image in the shared 412 KB inference workspace. */
static void pf_preprocess(uint8_t *workspace) {
  uint8_t *horizontal = workspace + PF_RAW_BYTES;
  for (unsigned y = 0; y < PF_HEIGHT; ++y) {
    for (unsigned x = 0; x < 128; ++x) {
      int32_t sum = 1 << (PF_PRECISION - 1);
      for (unsigned k = 0; k < pf_coeffs[x].count; ++k)
        sum += workspace[y * PF_WIDTH + 40 + pf_coeffs[x].start + k] * pf_coeffs[x].weight[k];
      horizontal[y * 128 + x] = (uint8_t)(sum >> PF_PRECISION);
    }
  }
  for (unsigned y = 0; y < 128; ++y) {
    for (unsigned x = 0; x < 128; ++x) {
      int32_t sum = 1 << (PF_PRECISION - 1);
      for (unsigned k = 0; k < pf_coeffs[y].count; ++k)
        sum += horizontal[(pf_coeffs[y].start + k) * 128 + x] * pf_coeffs[y].weight[k];
      workspace[y * 128 + x] = (uint8_t)(sum >> PF_PRECISION);
    }
  }
}
