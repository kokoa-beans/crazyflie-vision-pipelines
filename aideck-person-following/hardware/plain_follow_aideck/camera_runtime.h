/* Camera-loop configuration. Defaults preserve the historical diagnostic. */
#ifndef PF_CAMERA_RUNTIME_H
#define PF_CAMERA_RUNTIME_H
#include <stdint.h>

#ifndef PF_CAMERA_MAX_FRAMES
#define PF_CAMERA_MAX_FRAMES 120u
#endif
#ifndef PF_CAMERA_IMAGE_EVERY
#define PF_CAMERA_IMAGE_EVERY 1u
#endif
#if PF_CAMERA_MAX_FRAMES < 0 || PF_CAMERA_MAX_FRAMES > 0xfffffffeu
#error "PF_CAMERA_MAX_FRAMES must be 0 (continuous) or 1..4294967294"
#endif
#if PF_CAMERA_IMAGE_EVERY < 0 || PF_CAMERA_IMAGE_EVERY > 0xfffffffeu
#error "PF_CAMERA_IMAGE_EVERY must be 0 (tensors only) or 1..4294967294"
#endif

static inline int pf_camera_has_next(uint32_t completed) {
  /* Never reuse IDs within one boot, including in continuous mode. */
  if (completed == UINT32_MAX) return 0;
  return PF_CAMERA_MAX_FRAMES == 0 || completed < PF_CAMERA_MAX_FRAMES;
}

static inline int pf_camera_send_images(uint32_t id) {
#if PF_CAMERA_IMAGE_EVERY == 0
  (void)id;
  return 0;
#else
  return id != 0 && (id - 1u) % PF_CAMERA_IMAGE_EVERY == 0;
#endif
}
#endif
