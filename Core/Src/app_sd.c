#include "app_sd.h"

#include "fatfs.h"
#include "bsp_driver_sd.h"
#include <string.h>

/*
 * Stage values for app_sd_last_stage:
 *   0 = idle/not started
 *   1 = f_mount
 *   2 = f_open
 *   3 = f_read
 *   4 = content match
 *   5 = done
 */

volatile uint8_t  app_sd_test_done = 0U;
volatile uint8_t  app_sd_mount_ok = 0U;
volatile uint8_t  app_sd_open_ok = 0U;
volatile uint8_t  app_sd_read_ok = 0U;
volatile uint8_t  app_sd_match_ok = 0U;

volatile uint8_t  app_sd_last_stage = 0U;
volatile uint32_t app_sd_last_error = 0U;
volatile uint32_t app_sd_test_count = 0U;
volatile uint32_t app_sd_detect_override_count = 0U;
volatile uint32_t app_sd_read_len = 0U;

volatile char app_sd_read_buf[APP_SD_READ_BUF_SIZE];

/*
 * CubeMX generated FatFs often requires a Card-Detect GPIO.
 * Your current project uses PC13 only to satisfy CubeMX generation, but the
 * actual TF card socket may not have CD/DET connected to PC13.
 *
 * This strong definition overrides the weak BSP_SD_IsDetected() in
 * bsp_driver_sd.c, so SD/FatFs will always try to initialize the card.
 */
uint8_t BSP_SD_IsDetected(void)
{
  app_sd_detect_override_count++;
  return SD_PRESENT;
}

static void AppSD_ClearWatch(void)
{
  app_sd_test_done = 0U;
  app_sd_mount_ok = 0U;
  app_sd_open_ok = 0U;
  app_sd_read_ok = 0U;
  app_sd_match_ok = 0U;

  app_sd_last_stage = 0U;
  app_sd_last_error = 0U;
  app_sd_read_len = 0U;

  memset((void *)app_sd_read_buf, 0, sizeof(app_sd_read_buf));
}

void AppSD_TestOnce(void)
{
  FIL file;
  UINT br = 0U;
  FRESULT fr;

  app_sd_test_count++;
  AppSD_ClearWatch();

  app_sd_last_stage = 1U;
  fr = f_mount(&SDFatFS, (TCHAR const *)SDPath, 1U);
  app_sd_last_error = (uint32_t)fr;
  if (fr != FR_OK)
  {
    app_sd_test_done = 1U;
    return;
  }
  app_sd_mount_ok = 1U;

  app_sd_last_stage = 2U;
  fr = f_open(&file, APP_SD_TEST_FILE_NAME, FA_READ);
  app_sd_last_error = (uint32_t)fr;
  if (fr != FR_OK)
  {
    app_sd_test_done = 1U;
    return;
  }
  app_sd_open_ok = 1U;

  app_sd_last_stage = 3U;
  fr = f_read(&file, (void *)app_sd_read_buf, APP_SD_READ_BUF_SIZE - 1U, &br);
  app_sd_last_error = (uint32_t)fr;
  app_sd_read_len = (uint32_t)br;

  if (fr == FR_OK)
  {
    app_sd_read_ok = 1U;
    app_sd_read_buf[(br < (APP_SD_READ_BUF_SIZE - 1U)) ? br : (APP_SD_READ_BUF_SIZE - 1U)] = '\0';

    app_sd_last_stage = 4U;
    if (strstr((const char *)app_sd_read_buf, APP_SD_TEST_MAGIC_STRING) != NULL)
    {
      app_sd_match_ok = 1U;
    }
  }

  (void)f_close(&file);

  app_sd_last_stage = 5U;
  app_sd_test_done = 1U;
}