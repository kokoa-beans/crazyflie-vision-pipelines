/* Propellers-off startup/CPX diagnostic. No camera, network or motor control. */
#include "pmsis.h"
#include "bsp/bsp.h"
#include "cpx.h"
#include <stdint.h>
#include <stdio.h>

#define LED_PIN 2
static struct pi_device led;

static void heartbeat(void *arg) {
  (void)arg;
  uint32_t level = 0;
  for (;;) {
    pi_gpio_pin_write(&led, LED_PIN, level ^= 1u);
    vTaskDelay(250 / portTICK_PERIOD_MS);
  }
}

static void application(void *arg) {
  (void)arg;
  pi_bsp_init();
  struct pi_gpio_conf conf;
  pi_gpio_conf_init(&conf);
  pi_open_from_conf(&led, &conf);
  if (pi_gpio_open(&led)) {
    printf("PF_ERROR gpio_open\n");
    for (;;) vTaskDelay(1000 / portTICK_PERIOD_MS);
  }
  pi_gpio_pin_configure(&led, LED_PIN, PI_GPIO_OUTPUT);
  /* Keep blinking even when the CPX task blocks on a full transmit queue. */
  if (xTaskCreate(heartbeat, "pf_led", configMINIMAL_STACK_SIZE * 2,
                  NULL, tskIDLE_PRIORITY + 1, NULL) != pdPASS) {
    printf("PF_ERROR heartbeat_task\n");
    for (;;) vTaskDelay(1000 / portTICK_PERIOD_MS);
  }

  printf("PF_ALIVE uart_ready\n");
  cpxInit();
  uint32_t sequence = 0;
  for (;;) {
    cpxPrintToConsole(LOG_TO_CRTP, "PF_ALIVE seq=%lu ticks=%lu\n",
                      (unsigned long)sequence++,
                      (unsigned long)xTaskGetTickCount());
    vTaskDelay(1000 / portTICK_PERIOD_MS);
  }
}

int main(void) {
  return pmsis_kickoff((void *)application);
}
