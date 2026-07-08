#ifndef __CAMERA_H
#define __CAMERA_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/*
 * ESP32S3-Cam color detection I2C slave.
 * Current protocol:
 *   command 0x00 -> red block data
 *   command 0x01 -> blue block data
 *   command 0x02 -> green block data
 * Returned 4 bytes:
 *   center_x, center_y, width, length
 *
 * This H7 version uses only ONE target color for coordinate-note mapping.
 * Default target color is BLUE because it was the most stable in your test.
 */

#define CAMERA_OK              0x00U
#define CAMERA_ERROR           0x01U
#define CAMERA_NOT_FOUND       0x02U
#define CAMERA_NOT_INIT        0x03U
#define CAMERA_BAD_PARAM       0x04U
#define CAMERA_NO_OBJECT       0x05U

#define CAMERA_COLOR_RED_CMD    0x00U
#define CAMERA_COLOR_BLUE_CMD   0x01U
#define CAMERA_COLOR_GREEN_CMD  0x02U

/* Change this line if you want to use another color as the coordinate target. */
#define CAMERA_TARGET_COLOR_CMD CAMERA_COLOR_BLUE_CMD

#define CAMERA_TARGET_COLOR_NONE   0U
#define CAMERA_TARGET_COLOR_RED    1U
#define CAMERA_TARGET_COLOR_BLUE   2U
#define CAMERA_TARGET_COLOR_GREEN  3U

typedef struct
{
  uint8_t center_x;
  uint8_t center_y;
  uint8_t width;
  uint8_t length;
  uint8_t valid;
} Camera_ColorData_t;

/* ===================== Watch variables ===================== */

extern volatile uint8_t  camera_init_status;
extern volatile uint8_t  camera_read_status;
extern volatile uint8_t  camera_mgc_ready;
extern volatile uint8_t  camera_esp_ready;

extern volatile uint8_t  camera_red_valid;
extern volatile uint8_t  camera_red_x;
extern volatile uint8_t  camera_red_y;
extern volatile uint8_t  camera_red_w;
extern volatile uint8_t  camera_red_h;

extern volatile uint8_t  camera_blue_valid;
extern volatile uint8_t  camera_blue_x;
extern volatile uint8_t  camera_blue_y;
extern volatile uint8_t  camera_blue_w;
extern volatile uint8_t  camera_blue_h;

extern volatile uint8_t  camera_green_valid;
extern volatile uint8_t  camera_green_x;
extern volatile uint8_t  camera_green_y;
extern volatile uint8_t  camera_green_w;
extern volatile uint8_t  camera_green_h;

extern volatile uint8_t  camera_target_present;
extern volatile uint8_t  camera_target_color;
extern volatile uint8_t  camera_target_x;
extern volatile uint8_t  camera_target_y;
extern volatile uint8_t  camera_target_w;
extern volatile uint8_t  camera_target_h;

extern volatile uint32_t camera_task_count;
extern volatile uint32_t camera_read_ok_count;
extern volatile uint32_t camera_read_error_count;
extern volatile uint32_t camera_no_object_count;
extern volatile uint32_t camera_probe_count;
extern volatile uint32_t camera_last_read_tick;

extern volatile uint32_t camera_consecutive_error_count;
extern volatile uint32_t camera_i2c_recover_count;
extern volatile uint32_t camera_target_last_valid_tick;
extern volatile uint32_t camera_target_age_ms;
extern volatile uint8_t  camera_target_hold_active;

/* ===================== Public APIs ===================== */

uint8_t Camera_Init(I2C_HandleTypeDef *hi2c);
uint8_t Camera_Probe(void);
uint8_t Camera_ReadColor(uint8_t color_cmd, Camera_ColorData_t *data);
void Camera_Task(void);

#ifdef __cplusplus
}
#endif

#endif /* __CAMERA_H */