/* Propellers-off memory/file validation. No network execution or motor control. */
#include "pmsis.h"
#include "bsp/bsp.h"
#include "bsp/flash/hyperflash.h"
#include "bsp/ram/hyperram.h"
#include "bsp/fs.h"
#include "bsp/fs/readfs.h"
#include "file_specs.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#ifndef __PLATFORM_GVSOC__
#include "cpx.h"
#define LOG(...) cpxPrintToConsole(LOG_TO_CRTP, __VA_ARGS__)
#else
#define LOG(...) printf(__VA_ARGS__)
#endif

#define CHUNK 512u
#define L2_BYTES 412000u
static struct pi_device flash, fs, ram;
static uint8_t source[CHUNK], readback[CHUNK];
static const uint32_t ram_sizes[] = {4000000, 1500000, 1500000, 16384};
static uint32_t ram_addresses[4];
static const char * volatile stage = "runtime";
static volatile unsigned error, current_file, finished;
static uint32_t file_bytes[FILE_COUNT], flash_hashes[FILE_COUNT], ram_hashes[FILE_COUNT];

static uint32_t hash_bytes(uint32_t hash, const uint8_t *data, unsigned size) {
  for (unsigned i = 0; i < size; ++i) hash = (hash ^ data[i]) * 16777619u;
  return hash;
}

static void report(unsigned sequence) {
  LOG("PF_MEM_STATUS seq=%u stage=%s file=%u error=%u\n",
      sequence, stage, current_file, error);
  if (!finished || error) return;
  LOG("PF_MEM_BEGIN count=%u\n", FILE_COUNT);
  for (unsigned i = 0; i < FILE_COUNT; ++i) {
    LOG("PF_MEM_FILE index=%u bytes=%lu flash=%08lx ram=%08lx\n", i,
        (unsigned long)file_bytes[i], (unsigned long)flash_hashes[i],
        (unsigned long)ram_hashes[i]);
  }
  LOG("PF_MEM_PASS l2=%u l3=%u\n", L2_BYTES, 7016384u);
  LOG("PF_MEM_END\n");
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
    vTaskDelay(1000 / portTICK_PERIOD_MS);
  }
}
#endif

static unsigned check_memory(void) {
  stage = "flash_open";
  struct pi_hyperflash_conf flash_conf;
  pi_hyperflash_conf_init(&flash_conf);
  pi_open_from_conf(&flash, &flash_conf);
  if (pi_flash_open(&flash)) return 10;

  stage = "filesystem_mount";
  struct pi_readfs_conf fs_conf;
  pi_readfs_conf_init(&fs_conf);
  fs_conf.fs.flash = &flash;
  pi_open_from_conf(&fs, &fs_conf);
  if (pi_fs_mount(&fs)) return 11;

  stage = "ram_open";
  struct pi_hyperram_conf ram_conf;
  pi_hyperram_conf_init(&ram_conf);
  pi_open_from_conf(&ram, &ram_conf);
  if (pi_ram_open(&ram)) return 12;

  stage = "l2_allocate";
  uint8_t *l2 = pi_l2_malloc(L2_BYTES);
  if (!l2) return 13;
  memset(l2, 0xA5, L2_BYTES);
  volatile uint8_t *observed = l2;
  for (unsigned i = 0; i < L2_BYTES; ++i) if (observed[i] != 0xA5) return 14;

  stage = "l3_allocate";
  for (unsigned i = 0; i < 4; ++i) {
    /* External address zero is valid; use the allocator's return status. */
    if (pi_ram_alloc(&ram, &ram_addresses[i], ram_sizes[i])) return 15;
  }

  stage = "ram_patterns";
  for (unsigned region = 0; region < 4; ++region) {
    uint32_t offsets[] = {0, (ram_sizes[region] / 2u) & ~3u,
                          ram_sizes[region] - CHUNK};
    for (unsigned location = 0; location < 3; ++location) {
      for (unsigned i = 0; i < CHUNK; ++i)
        source[i] = (uint8_t)(i * 37u + region * 19u + location);
      uint32_t address = ram_addresses[region] + offsets[location];
      pi_ram_write(&ram, address, source, CHUNK);
      memset(readback, 0, CHUNK);
      pi_ram_read(&ram, address, readback, CHUNK);
      if (memcmp(source, readback, CHUNK)) return 16;
    }
  }

  uint32_t weight_offset = 0;
  for (unsigned i = 0; i < FILE_COUNT; ++i) {
    current_file = i;
    stage = "file_open";
    pi_fs_file_t *fd = pi_fs_open(&fs, file_specs[i].name, 0);
    if (!fd) return 20;
    if (fd->size != file_specs[i].size) { pi_fs_close(fd); return 21; }
    const unsigned input = i == FILE_COUNT - 1;
    if ((!input && weight_offset + fd->size > ram_sizes[0]) ||
        (input && fd->size > ram_sizes[3])) { pi_fs_close(fd); return 22; }
    uint32_t address = input ? ram_addresses[3] : ram_addresses[0] + weight_offset;
    uint32_t flash_hash = 2166136261u, ram_hash = 2166136261u, offset = 0;
    while (offset < fd->size) {
      stage = "file_read";
      unsigned count = fd->size - offset;
      if (count > CHUNK) count = CHUNK;
      int32_t actual = pi_fs_read(fd, source, count);
      /* A zero/negative read must fail instead of looping indefinitely. */
      if (actual <= 0 || (unsigned)actual > count) { pi_fs_close(fd); return 23; }
      flash_hash = hash_bytes(flash_hash, source, actual);
      stage = "file_ram_write";
      pi_ram_write(&ram, address + offset, source, actual);
      stage = "file_ram_read";
      memset(readback, 0, actual);
      pi_ram_read(&ram, address + offset, readback, actual);
      if (memcmp(source, readback, actual)) { pi_fs_close(fd); return 24; }
      ram_hash = hash_bytes(ram_hash, readback, actual);
      offset += actual;
    }
    pi_fs_close(fd);
    file_bytes[i] = offset;
    flash_hashes[i] = flash_hash;
    ram_hashes[i] = ram_hash;
    stage = "file_hash";
    if (flash_hash != file_specs[i].fnv1a32 || ram_hash != flash_hash) return 25;
    if (!input) weight_offset += offset;
  }
  /* Retain the allocations while reporting; this checks simultaneous capacity. */
  stage = "complete";
  return 0;
}

static void application(void *arg) {
  (void)arg;
#ifndef __PLATFORM_GVSOC__
  pi_bsp_init();
  struct pi_gpio_conf conf;
  pi_gpio_conf_init(&conf);
  pi_open_from_conf(&led, &conf);
  if (pi_gpio_open(&led)) {
    printf("PF_ERROR gpio_open\n");
    for (;;) vTaskDelay(1000 / portTICK_PERIOD_MS);
  }
  pi_gpio_pin_configure(&led, 2, PI_GPIO_OUTPUT);
  if (xTaskCreate(heartbeat, "pf_led", configMINIMAL_STACK_SIZE * 2,
                  NULL, tskIDLE_PRIORITY + 1, NULL) != pdPASS) {
    printf("PF_ERROR heartbeat_task\n");
    for (;;) vTaskDelay(1000 / portTICK_PERIOD_MS);
  }
  cpxInit();
  if (xTaskCreate(reporter, "pf_status", configMINIMAL_STACK_SIZE * 4,
                  NULL, tskIDLE_PRIORITY + 1, NULL) != pdPASS) {
    for (;;) {
      LOG("PF_MEM_STATUS seq=0 stage=reporter_create file=0 error=30\n");
      vTaskDelay(1000 / portTICK_PERIOD_MS);
    }
  }
#endif
  error = check_memory();
  __asm__ volatile("" ::: "memory");
  finished = 1;
#ifdef __PLATFORM_GVSOC__
  report(0);
  pmsis_exit(error ? -1 : 0);
#else
  for (;;) vTaskDelay(1000 / portTICK_PERIOD_MS);
#endif
}

int main(void) {
  return pmsis_kickoff((void *)application);
}
