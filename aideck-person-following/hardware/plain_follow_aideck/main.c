/* Propellers-off fixed-input GAP8 validation. No flight control. */
#include "mem.h"
#include "network.h"
#include "pmsis.h"
#include "bsp/bsp.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#ifndef __PLATFORM_GVSOC__
#include "cpx.h"
#define PF_LOG(...) cpxPrintToConsole(LOG_TO_CRTP, __VA_ARGS__)
#else
#define PF_LOG(...) printf(__VA_ARGS__)
#endif

#define INPUT_BYTES 16384u
#define L2_BUFFER_BYTES 412000u
#define OUTPUT_COUNT 14u
static const char * volatile stage = "runtime";
static volatile int layer = -1;
static volatile unsigned error_code, result_ready;
static uint32_t input_hash, inference_us;
static int32_t result[OUTPUT_COUNT];

/* The temporary generated-code copy calls these without changing model math. */
void pf_set_stage(const char *value) { stage = value; }
void pf_set_layer(unsigned value) { layer = value; stage = "layer"; }
void pf_abort(unsigned code) __attribute__((noreturn));
void pf_abort(unsigned code) {
  error_code = code;
#ifdef __PLATFORM_GVSOC__
  PF_LOG("PF_ERROR code=%u stage=%s layer=%d\n", code, stage, layer);
  pmsis_exit(-1);
#endif
  for (;;) vTaskDelay(1000 / portTICK_PERIOD_MS);
}

static uint32_t fnv1a32(const uint8_t *data, size_t size) {
  uint32_t hash = 2166136261u;
  for (size_t i = 0; i < size; ++i) hash = (hash ^ data[i]) * 16777619u;
  return hash;
}

static void report(unsigned sequence) {
  PF_LOG("PF_STATUS seq=%u stage=%s layer=%d error=%u\n",
         sequence, stage, layer, error_code);
  if (!result_ready || error_code) return;
  PF_LOG("PF_INPUT count=%u fnv1a32=%08lx\n", INPUT_BYTES, (unsigned long)input_hash);
  PF_LOG("PF_TIMING inference_us=%lu\n", (unsigned long)inference_us);
  PF_LOG("PF_TENSOR_BEGIN count=%u\n", OUTPUT_COUNT);
  for (unsigned i = 0; i < OUTPUT_COUNT; ++i)
    PF_LOG("PF_TENSOR index=%u value=%ld\n", i, (long)result[i]);
  PF_LOG("PF_TENSOR_END\n");
}

#ifndef __PLATFORM_GVSOC__
static struct pi_device led;
static void heartbeat(void *arg) {
  (void)arg;
  uint32_t level = 0;
  for (;;) {
    pi_gpio_pin_write(&led, 2, level ^= 1u);
    vTaskDelay(250 / portTICK_PERIOD_MS);
  }
}
static void reporter(void *arg) {
  (void)arg;
  unsigned sequence = 0;
  for (;;) {
    report(sequence++);
    vTaskDelay(2000 / portTICK_PERIOD_MS);
  }
}
#endif

static void application(void *arg) {
  (void)arg;
#ifndef __PLATFORM_GVSOC__
  pi_bsp_init();
  struct pi_gpio_conf conf;
  pi_gpio_conf_init(&conf);
  pi_open_from_conf(&led, &conf);
  if (pi_gpio_open(&led)) pf_abort(40);
  pi_gpio_pin_configure(&led, 2, PI_GPIO_OUTPUT);
  if (xTaskCreate(heartbeat, "pf_led", configMINIMAL_STACK_SIZE * 2,
                  NULL, tskIDLE_PRIORITY + 1, NULL) != pdPASS) pf_abort(41);
  cpxInit();
  if (xTaskCreate(reporter, "pf_status", configMINIMAL_STACK_SIZE * 4,
                  NULL, tskIDLE_PRIORITY + 1, NULL) != pdPASS) {
    for (;;) {
      PF_LOG("PF_ERROR reporter_create\n");
      vTaskDelay(1000 / portTICK_PERIOD_MS);
    }
  }
#endif
  pf_set_stage("memory_init");
  mem_init();
  pf_set_stage("weights_load");
  network_initialize();
  pf_set_stage("buffers_allocate");
  uint8_t *buffer = pi_l2_malloc(L2_BUFFER_BYTES);
  void *ram_input = ram_malloc(INPUT_BYTES);
  if (buffer == NULL || ram_input == NULL) pf_abort(10);
  pf_set_stage("input_load");
  if (load_file_to_ram(ram_input, "inputs.hex") != INPUT_BYTES) pf_abort(11);
  ram_read(buffer, ram_input, INPUT_BYTES);
  input_hash = fnv1a32(buffer, INPUT_BYTES);
  pf_set_stage("inference");
  uint32_t start = pi_time_get_us();
  network_run(buffer, L2_BUFFER_BYTES, buffer, 0, 1);
  inference_us = pi_time_get_us() - start;
  memcpy(result, buffer, sizeof(result));
  pf_set_stage("cleanup");
  ram_free(ram_input, INPUT_BYTES);
  pi_l2_free(buffer, L2_BUFFER_BYTES);
  network_terminate();
  pf_set_stage("complete");
  __asm__ volatile("" ::: "memory");
  result_ready = 1;
#ifdef __PLATFORM_GVSOC__
  report(0);
  pmsis_exit(0);
#else
  /* Retain and repeat the result rather than exiting before a client connects. */
  for (;;) vTaskDelay(1000 / portTICK_PERIOD_MS);
#endif
}

int main(void) {
  return pmsis_kickoff((void *)application);
}
