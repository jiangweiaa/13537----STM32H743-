#ifndef __APP_SD_H
#define __APP_SD_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

/*
 * Minimal SD/FatFs verification module.
 *
 * Test file on SD card root:
 *   /SDTEST.TXT
 *
 * File content should contain:
 *   STM32H7_SD_TEST_V1
 */

#define APP_SD_TEST_FILE_NAME      "0:/SDTEST.TXT"
#define APP_SD_TEST_MAGIC_STRING   "STM32H7_SD_TEST_V1"
#define APP_SD_READ_BUF_SIZE       128U

/* Watch variables */
extern volatile uint8_t  app_sd_test_done;
extern volatile uint8_t  app_sd_mount_ok;
extern volatile uint8_t  app_sd_open_ok;
extern volatile uint8_t  app_sd_read_ok;
extern volatile uint8_t  app_sd_match_ok;

extern volatile uint8_t  app_sd_last_stage;
extern volatile uint32_t app_sd_last_error;
extern volatile uint32_t app_sd_test_count;
extern volatile uint32_t app_sd_detect_override_count;
extern volatile uint32_t app_sd_read_len;

extern volatile char app_sd_read_buf[APP_SD_READ_BUF_SIZE];

void AppSD_TestOnce(void);

#ifdef __cplusplus
}
#endif

#endif /* __APP_SD_H */