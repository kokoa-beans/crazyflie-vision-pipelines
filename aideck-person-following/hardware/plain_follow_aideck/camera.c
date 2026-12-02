/* Stationary camera/model logger. No arming, CRTP commands or motor control.
 * Himax/AP setup follows Bitcraze's GPLv3 2025.02 wifi-img-streamer example:
 * https://github.com/bitcraze/aideck-gap8-examples/tree/2025.02/examples/other/wifi-img-streamer
 */
#include "mem.h"
#include "network.h"
#include "pmsis.h"
#include "bsp/bsp.h"
#include "preprocess.h"
#include "camera_runtime.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define WORKSPACE_BYTES 412000u
static const char * volatile stage = "runtime";
static volatile int layer = -1;
static volatile unsigned error_code, frame_id;
static volatile uint32_t flash_app_size, flash_magic;
static volatile int flash_partition_rc = -999;
void pf_flash_probe(uint32_t app_size, uint32_t magic, int rc) {
  flash_app_size = app_size;
  flash_magic = magic;
  flash_partition_rc = rc;
}

void pf_set_stage(const char *value) { stage = value; }
void pf_set_layer(unsigned value) { layer = value; stage = "layer"; }
void pf_abort(unsigned code) __attribute__((noreturn));

#ifndef PF_CAMERA_YAW_BENCH
static uint32_t checksum(const uint8_t *data, unsigned size) {
  uint32_t hash = 2166136261u;
  for (unsigned i = 0; i < size; ++i) hash = (hash ^ data[i]) * 16777619u;
  return hash;
}
#endif

#ifndef __PLATFORM_GVSOC__
#include "bsp/camera/himax.h"
#include "cpx.h"
#ifdef PF_CAMERA_YAW_BENCH
#include "yaw_intent.h"
#else
#include "wifi.h"
#endif
static struct pi_device camera, led;
#ifndef PF_CAMERA_YAW_BENCH
static CPXPacket_t tx, wifi_rx;
static SemaphoreHandle_t tx_lock;
static volatile unsigned client_connected;

/* Binary records are a 32-byte header followed by CPX payload chunks. */
typedef struct {
  uint32_t magic, id, kind, bytes, fnv, capture_us, preprocess_us, inference_us;
} Record;

static void send_record(unsigned kind, const void *data, unsigned bytes,
                        uint32_t capture, uint32_t preprocess, uint32_t inference) {
  Record header = {0x31564650u, frame_id, kind, bytes,
                   checksum(data, bytes), capture, preprocess, inference};
  xSemaphoreTake(tx_lock, portMAX_DELAY);
  cpxInitRoute(CPX_T_GAP8, CPX_T_WIFI_HOST, CPX_F_APP, &tx.route);
  memcpy(tx.data, &header, sizeof(header));
  tx.dataLength = sizeof(header);
  cpxSendPacketBlocking(&tx);
  for (unsigned offset = 0; offset < bytes;) {
    unsigned count = bytes - offset;
    if (count > 512) count = 512;
    memcpy(tx.data, (const uint8_t *)data + offset, count);
    tx.dataLength = count;
    cpxSendPacketBlocking(&tx);
    offset += count;
  }
  xSemaphoreGive(tx_lock);
}
#endif

static void heartbeat(void *arg) {
  (void)arg;
  unsigned value = 0;
  for (;;) {
    pi_gpio_pin_write(&led, 2, value ^= 1u);
    vTaskDelay(250 / portTICK_PERIOD_MS);
  }
}

static void reporter(void *arg) {
  (void)arg;
  unsigned sequence = 0;
  for (;;) {
#ifndef PF_CAMERA_YAW_BENCH
    xSemaphoreTake(tx_lock, portMAX_DELAY);
#endif
    cpxPrintToConsole(LOG_TO_CRTP,
        "PF_CAM seq=%u frame=%u stage=%s layer=%d error=%u\n",
        sequence++, frame_id, stage, layer, error_code);
    cpxPrintToConsole(LOG_TO_CRTP, "PF_FLASH size=%08lx magic=%08lx rc=%d\n",
                     (unsigned long)flash_app_size, (unsigned long)flash_magic,
                     flash_partition_rc);
#ifndef PF_CAMERA_YAW_BENCH
    xSemaphoreGive(tx_lock);
#endif
    vTaskDelay(2000 / portTICK_PERIOD_MS);
  }
}

#ifndef PF_CAMERA_YAW_BENCH
static void wifi_receiver(void *arg) {
  (void)arg;
  for (;;) {
    cpxReceivePacketBlocking(CPX_F_WIFI_CTRL, &wifi_rx);
    if (wifi_rx.dataLength >= 2 &&
        wifi_rx.data[0] == WIFI_CTRL_STATUS_CLIENT_CONNECTED)
      client_connected = wifi_rx.data[1];
  }
}

static void start_ap(void) {
  static const char ssid[] = "WiFi streaming example";
  xSemaphoreTake(tx_lock, portMAX_DELAY);
  cpxInitRoute(CPX_T_GAP8, CPX_T_ESP32, CPX_F_WIFI_CTRL, &tx.route);
  tx.data[0] = WIFI_CTRL_SET_SSID;
  memcpy(tx.data + 1, ssid, sizeof(ssid));
  tx.dataLength = 1 + sizeof(ssid);
  cpxSendPacketBlocking(&tx);
  tx.data[0] = WIFI_CTRL_WIFI_CONNECT;
  tx.data[1] = 1;
  tx.dataLength = 2;
  cpxSendPacketBlocking(&tx);
  xSemaphoreGive(tx_lock);
}
#endif

static void open_camera(void) {
  struct pi_himax_conf conf;
  pi_himax_conf_init(&conf);
  conf.format = PI_CAMERA_QVGA;
  pi_open_from_conf(&camera, &conf);
  if (pi_camera_open(&camera)) pf_abort(50);
  pi_camera_control(&camera, PI_CAMERA_CMD_START, 0);
  uint8_t value = 3, actual = 0;
  pi_camera_reg_set(&camera, 0x0101, &value);
  pi_time_wait_us(1000000);
  pi_camera_reg_get(&camera, 0x0101, &actual);
  if (actual != value) pf_abort(51);
  pi_camera_control(&camera, PI_CAMERA_CMD_STOP, 0);
  pi_camera_control(&camera, PI_CAMERA_CMD_AEG_INIT, 0);
}
#endif

void pf_abort(unsigned code) {
  error_code = code;
#ifdef __PLATFORM_GVSOC__
  printf("PF_ERROR code=%u stage=%s layer=%d\n", code, stage, layer);
  pmsis_exit(-1);
#endif
  for (;;) vTaskDelay(1000 / portTICK_PERIOD_MS);
}

static void application(void *arg) {
  (void)arg;
#ifndef __PLATFORM_GVSOC__
  pi_bsp_init();
  struct pi_gpio_conf gpio_conf;
  pi_gpio_conf_init(&gpio_conf);
  pi_open_from_conf(&led, &gpio_conf);
  if (pi_gpio_open(&led)) pf_abort(40);
  pi_gpio_pin_configure(&led, 2, PI_GPIO_OUTPUT);
  if (xTaskCreate(heartbeat, "pf_led", configMINIMAL_STACK_SIZE * 2,
                  NULL, tskIDLE_PRIORITY + 1, NULL) != pdPASS) pf_abort(41);
  cpxInit();
#ifndef PF_CAMERA_YAW_BENCH
  tx_lock = xSemaphoreCreateMutex();
  if (!tx_lock) pf_abort(42);
  cpxEnableFunction(CPX_F_WIFI_CTRL);
  if (xTaskCreate(wifi_receiver, "pf_wifi", configMINIMAL_STACK_SIZE * 2,
                  NULL, tskIDLE_PRIORITY + 1, NULL) != pdPASS) pf_abort(43);
#endif
  if (xTaskCreate(reporter, "pf_status", configMINIMAL_STACK_SIZE * 4,
                  NULL, tskIDLE_PRIORITY + 1, NULL) != pdPASS) pf_abort(44);
#endif
  stage = "memory_init";
  mem_init();
  stage = "weights_load";
  network_initialize();
#ifndef __PLATFORM_GVSOC__
  stage = "camera_open";
  open_camera();
#endif
  stage = "workspace_allocate";
  uint8_t *workspace = pi_l2_malloc(WORKSPACE_BYTES);
  if (!workspace) pf_abort(10);
#ifdef __PLATFORM_GVSOC__
  void *raw = ram_malloc(PF_RAW_BYTES);
  if (!raw || load_file_to_ram(raw, "camera_fixture.bin") != PF_RAW_BYTES) pf_abort(11);
  /* Two inferences reuse the initialized network to check repeated execution. */
  for (unsigned i = 0; i < 2; ++i) {
    ram_read(workspace, raw, PF_RAW_BYTES);
    pf_preprocess(workspace);
    uint32_t input_hash = checksum(workspace, PF_INPUT_BYTES);
    network_run(workspace, WORKSPACE_BYTES, workspace, 0, 1);
    printf("PF_INPUT count=%u fnv1a32=%08lx\n", PF_INPUT_BYTES, (unsigned long)input_hash);
    printf("PF_TENSOR_BEGIN count=14\n");
    for (unsigned j = 0; j < 14; ++j)
      printf("PF_TENSOR index=%u value=%ld\n", j, (long)((int32_t *)workspace)[j]);
    printf("PF_TENSOR_END\n");
  }
  pmsis_exit(0);
#else
#ifndef PF_CAMERA_YAW_BENCH
  stage = "wifi_ap_setup";
  start_ap();
  stage = "waiting_for_wifi_client";
#endif
  for (frame_id = 0; pf_camera_has_next(frame_id);) {
#ifndef PF_CAMERA_YAW_BENCH
    if (!client_connected) {
      vTaskDelay(100 / portTICK_PERIOD_MS);
      continue;
    }
#endif
    ++frame_id;
#ifndef PF_CAMERA_YAW_BENCH
    int send_images = pf_camera_send_images(frame_id);
#endif
    layer = -1;
    stage = "camera_capture";
    uint32_t start;
#ifndef PF_CAMERA_YAW_BENCH
    start = pi_time_get_us();
#endif
    pi_task_t done;
    pi_camera_capture_async(&camera, workspace, PF_RAW_BYTES, pi_task_block(&done));
    pi_camera_control(&camera, PI_CAMERA_CMD_START, 0);
    pi_task_wait_on(&done);
    pi_camera_control(&camera, PI_CAMERA_CMD_STOP, 0);
#ifndef PF_CAMERA_YAW_BENCH
    uint32_t capture = pi_time_get_us() - start;
    if (send_images) {
      stage = "send_raw";
      send_record(1, workspace, PF_RAW_BYTES, capture, 0, 0);
    }
    start = pi_time_get_us();
#endif
    stage = "preprocess";
    pf_preprocess(workspace);
#ifndef PF_CAMERA_YAW_BENCH
    uint32_t preprocess = pi_time_get_us() - start;
    if (send_images) {
      stage = "send_input";
      send_record(2, workspace, PF_INPUT_BYTES, capture, preprocess, 0);
    }
#endif
    stage = "inference";
    start = pi_time_get_us();
    network_run(workspace, WORKSPACE_BYTES, workspace, 0, 1);
    uint32_t inference = pi_time_get_us() - start;
#ifdef PF_CAMERA_YAW_BENCH
    PfYawIntent intent = pf_yaw_intent((const int32_t *)workspace);
    stage = "report_yaw";
    cpxPrintToConsole(LOG_TO_CRTP,
        "PF_YAW frame=%u bin=%u visible=%u yaw=%d inference_us=%lu\n",
        frame_id, intent.x_bin, (unsigned)intent.visible, intent.yaw_deg_s,
        (unsigned long)inference);
#else
    stage = "send_result";
    send_record(3, workspace, 56, capture, preprocess, inference);
    stage = "waiting_for_wifi_client";
#endif
    vTaskDelay(100 / portTICK_PERIOD_MS);
  }
  stage = "frame_limit_reached";
  for (;;) vTaskDelay(1000 / portTICK_PERIOD_MS);
#endif
}

int main(void) { return pmsis_kickoff((void *)application); }
