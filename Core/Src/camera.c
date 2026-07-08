#include "camera.h"

#define CAMERA_7BIT_ADDR             0x52U
#define CAMERA_I2C_ADDR              (CAMERA_7BIT_ADDR << 1)

/*
 * Shared-I2C anti-blocking settings.
 * Keep every I2C transaction short, do not clear coordinates on one failure,
 * and only clear the target after a long continuous lost interval.
 */
#define CAMERA_I2C_TIMEOUT_MS        3U
#define CAMERA_READ_PERIOD_MS        80U
#define CAMERA_REPROBE_PERIOD_MS     500U
#define CAMERA_TARGET_HOLD_MS        60000U
#define CAMERA_I2C_RECOVER_ERRORS    16U

#define CAMERA_MIN_BLOB_SIZE         3U
#define CAMERA_MIN_BLOB_AREA         18U

static I2C_HandleTypeDef *camera_i2c = NULL;
static uint32_t camera_last_task_tick = 0U;
static uint32_t camera_last_probe_tick = 0U;

/* ===================== Watch variables ===================== */

volatile uint8_t  camera_init_status = 0xFFU;
volatile uint8_t  camera_read_status = 0xFFU;
volatile uint8_t  camera_mgc_ready = 0U;
volatile uint8_t  camera_esp_ready = 0U;

volatile uint8_t  camera_red_valid = 0U;
volatile uint8_t  camera_red_x = 0U;
volatile uint8_t  camera_red_y = 0U;
volatile uint8_t  camera_red_w = 0U;
volatile uint8_t  camera_red_h = 0U;

volatile uint8_t  camera_blue_valid = 0U;
volatile uint8_t  camera_blue_x = 0U;
volatile uint8_t  camera_blue_y = 0U;
volatile uint8_t  camera_blue_w = 0U;
volatile uint8_t  camera_blue_h = 0U;

volatile uint8_t  camera_green_valid = 0U;
volatile uint8_t  camera_green_x = 0U;
volatile uint8_t  camera_green_y = 0U;
volatile uint8_t  camera_green_w = 0U;
volatile uint8_t  camera_green_h = 0U;

/*
 * camera_target_present:
 *   0 = no valid target color block
 *   1 = target valid or held from last valid read
 *
 * camera_target_color:
 *   0 = none
 *   1 = red selected
 *   2 = blue selected
 *   3 = green selected
 */
volatile uint8_t  camera_target_present = 0U;
volatile uint8_t  camera_target_color = 0U;
volatile uint8_t  camera_target_x = 0U;
volatile uint8_t  camera_target_y = 0U;
volatile uint8_t  camera_target_w = 0U;
volatile uint8_t  camera_target_h = 0U;

volatile uint32_t camera_task_count = 0U;
volatile uint32_t camera_read_ok_count = 0U;
volatile uint32_t camera_read_error_count = 0U;
volatile uint32_t camera_no_object_count = 0U;
volatile uint32_t camera_probe_count = 0U;
volatile uint32_t camera_last_read_tick = 0U;

/* Anti-blocking / hold watch variables. */
volatile uint32_t camera_consecutive_error_count = 0U;
volatile uint32_t camera_i2c_recover_count = 0U;
volatile uint32_t camera_target_last_valid_tick = 0U;
volatile uint32_t camera_target_age_ms = 0U;
volatile uint8_t  camera_target_hold_active = 0U;

static uint8_t Camera_IsBlobValid(const Camera_ColorData_t *data)
{
  uint16_t area;

  if (data == NULL)
  {
    return 0U;
  }

  area = (uint16_t)data->width * (uint16_t)data->length;

  if ((data->width >= CAMERA_MIN_BLOB_SIZE) &&
      (data->length >= CAMERA_MIN_BLOB_SIZE) &&
      (area >= CAMERA_MIN_BLOB_AREA))
  {
    return 1U;
  }

  return 0U;
}

static uint8_t Camera_ColorIdFromCmd(uint8_t color_cmd)
{
  if (color_cmd == CAMERA_COLOR_RED_CMD)
  {
    return CAMERA_TARGET_COLOR_RED;
  }
  else if (color_cmd == CAMERA_COLOR_BLUE_CMD)
  {
    return CAMERA_TARGET_COLOR_BLUE;
  }
  else if (color_cmd == CAMERA_COLOR_GREEN_CMD)
  {
    return CAMERA_TARGET_COLOR_GREEN;
  }

  return CAMERA_TARGET_COLOR_NONE;
}

static void Camera_ClearTargetWatch(void)
{
  camera_target_present = 0U;
  camera_target_color = CAMERA_TARGET_COLOR_NONE;
  camera_target_x = 0U;
  camera_target_y = 0U;
  camera_target_w = 0U;
  camera_target_h = 0U;
  camera_target_hold_active = 0U;
  camera_target_age_ms = 0U;
}

static void Camera_ClearAllWatchData(void)
{
  camera_red_valid = 0U;
  camera_red_x = 0U;
  camera_red_y = 0U;
  camera_red_w = 0U;
  camera_red_h = 0U;

  camera_blue_valid = 0U;
  camera_blue_x = 0U;
  camera_blue_y = 0U;
  camera_blue_w = 0U;
  camera_blue_h = 0U;

  camera_green_valid = 0U;
  camera_green_x = 0U;
  camera_green_y = 0U;
  camera_green_w = 0U;
  camera_green_h = 0U;

  Camera_ClearTargetWatch();
}

static void Camera_UpdateColorWatch(uint8_t color_cmd, const Camera_ColorData_t *data)
{
  uint8_t valid;
  uint8_t x;
  uint8_t y;
  uint8_t w;
  uint8_t h;

  if (data == NULL)
  {
    return;
  }

  valid = data->valid;
  x = data->center_x;
  y = data->center_y;
  w = data->width;
  h = data->length;

  if (color_cmd == CAMERA_COLOR_RED_CMD)
  {
    camera_red_valid = valid;
    camera_red_x = x;
    camera_red_y = y;
    camera_red_w = w;
    camera_red_h = h;
  }
  else if (color_cmd == CAMERA_COLOR_BLUE_CMD)
  {
    camera_blue_valid = valid;
    camera_blue_x = x;
    camera_blue_y = y;
    camera_blue_w = w;
    camera_blue_h = h;
  }
  else if (color_cmd == CAMERA_COLOR_GREEN_CMD)
  {
    camera_green_valid = valid;
    camera_green_x = x;
    camera_green_y = y;
    camera_green_w = w;
    camera_green_h = h;
  }
}

static void Camera_MarkColorInvalidButKeepXY(uint8_t color_cmd)
{
  if (color_cmd == CAMERA_COLOR_RED_CMD)
  {
    camera_red_valid = 0U;
  }
  else if (color_cmd == CAMERA_COLOR_BLUE_CMD)
  {
    camera_blue_valid = 0U;
  }
  else if (color_cmd == CAMERA_COLOR_GREEN_CMD)
  {
    camera_green_valid = 0U;
  }
}

static void Camera_UpdateTargetWatch(uint8_t color_cmd, const Camera_ColorData_t *data, uint32_t now_tick)
{
  if ((data == NULL) || (data->valid == 0U))
  {
    return;
  }

  camera_target_present = 1U;
  camera_target_color = Camera_ColorIdFromCmd(color_cmd);
  camera_target_x = data->center_x;
  camera_target_y = data->center_y;
  camera_target_w = data->width;
  camera_target_h = data->length;

  camera_target_last_valid_tick = now_tick;
  camera_target_age_ms = 0U;
  camera_target_hold_active = 1U;
}

static void Camera_ExpireTargetIfNeeded(uint32_t now_tick)
{
  if (camera_target_hold_active == 0U)
  {
    /* Never got a valid target before: keep empty. */
    camera_target_present = 0U;
    camera_target_color = CAMERA_TARGET_COLOR_NONE;
    camera_target_age_ms = 0U;
    return;
  }

  camera_target_age_ms = now_tick - camera_target_last_valid_tick;

  /* Demo behavior: once a blue target has been recognized, keep the last
     valid coordinate even when ESP32 temporarily returns no object. */
  camera_target_present = 1U;
}

static void Camera_RecoverI2CIfNeeded(void)
{
  if (camera_i2c == NULL)
  {
    return;
  }

  if (camera_consecutive_error_count < CAMERA_I2C_RECOVER_ERRORS)
  {
    return;
  }

  camera_consecutive_error_count = 0U;
  camera_i2c_recover_count++;

  /* Recovery is intentionally rare. Frequent DeInit/Init can itself cause jitter. */
  (void)HAL_I2C_DeInit(camera_i2c);
  HAL_Delay(1U);
  (void)HAL_I2C_Init(camera_i2c);

  camera_esp_ready = 0U;
}

uint8_t Camera_Init(I2C_HandleTypeDef *hi2c)
{
  if (hi2c == NULL)
  {
    camera_i2c = NULL;
    camera_init_status = CAMERA_BAD_PARAM;
    return camera_init_status;
  }

  camera_i2c = hi2c;
  camera_last_task_tick = HAL_GetTick();
  camera_last_probe_tick = 0U;

  Camera_ClearAllWatchData();

  camera_task_count = 0U;
  camera_read_ok_count = 0U;
  camera_read_error_count = 0U;
  camera_no_object_count = 0U;
  camera_probe_count = 0U;
  camera_last_read_tick = 0U;
  camera_consecutive_error_count = 0U;
  camera_i2c_recover_count = 0U;
  camera_target_last_valid_tick = 0U;

  camera_init_status = Camera_Probe();
  return camera_init_status;
}

uint8_t Camera_Probe(void)
{
  HAL_StatusTypeDef ret_esp;

  if (camera_i2c == NULL)
  {
    camera_read_status = CAMERA_NOT_INIT;
    return CAMERA_NOT_INIT;
  }

  camera_probe_count++;

  /* Only probe ESP32. Do not probe MGC3130 here, to reduce shared-I2C traffic. */
  ret_esp = HAL_I2C_IsDeviceReady(camera_i2c,
                                  CAMERA_I2C_ADDR,
                                  1U,
                                  CAMERA_I2C_TIMEOUT_MS);

  camera_esp_ready = (ret_esp == HAL_OK) ? 1U : 0U;
  camera_mgc_ready = 0U;

  if (camera_esp_ready != 0U)
  {
    camera_read_status = CAMERA_OK;
    return CAMERA_OK;
  }

  camera_read_status = CAMERA_NOT_FOUND;
  return CAMERA_NOT_FOUND;
}

uint8_t Camera_ReadColor(uint8_t color_cmd, Camera_ColorData_t *data)
{
  HAL_StatusTypeDef ret;
  uint8_t cmd;
  uint8_t rx_buf[4];

  if (camera_i2c == NULL)
  {
    return CAMERA_NOT_INIT;
  }

  if (data == NULL)
  {
    return CAMERA_BAD_PARAM;
  }

  if ((color_cmd != CAMERA_COLOR_RED_CMD) &&
      (color_cmd != CAMERA_COLOR_BLUE_CMD) &&
      (color_cmd != CAMERA_COLOR_GREEN_CMD))
  {
    return CAMERA_BAD_PARAM;
  }

  data->center_x = 0U;
  data->center_y = 0U;
  data->width = 0U;
  data->length = 0U;
  data->valid = 0U;

  cmd = color_cmd;

  ret = HAL_I2C_Master_Transmit(camera_i2c,
                                CAMERA_I2C_ADDR,
                                &cmd,
                                1U,
                                CAMERA_I2C_TIMEOUT_MS);

  if (ret != HAL_OK)
  {
    return CAMERA_ERROR;
  }

  /* Short wait for ESP32 Wire.onReceive -> Wire.onRequest handoff. */
  HAL_Delay(1U);

  ret = HAL_I2C_Master_Receive(camera_i2c,
                               CAMERA_I2C_ADDR,
                               rx_buf,
                               4U,
                               CAMERA_I2C_TIMEOUT_MS);

  if (ret != HAL_OK)
  {
    return CAMERA_ERROR;
  }

  data->center_x = rx_buf[0];
  data->center_y = rx_buf[1];
  data->width = rx_buf[2];
  data->length = rx_buf[3];
  data->valid = Camera_IsBlobValid(data);

  return CAMERA_OK;
}

void Camera_Task(void)
{
  Camera_ColorData_t target;
  uint8_t target_status;
  uint32_t now_tick;

  if (camera_i2c == NULL)
  {
    camera_read_status = CAMERA_NOT_INIT;
    return;
  }

  now_tick = HAL_GetTick();

  if ((now_tick - camera_last_task_tick) < CAMERA_READ_PERIOD_MS)
  {
    return;
  }

  camera_last_task_tick = now_tick;
  camera_last_read_tick = now_tick;
  camera_task_count++;

  if (camera_esp_ready == 0U)
  {
    camera_read_status = CAMERA_NOT_FOUND;
    Camera_ExpireTargetIfNeeded(now_tick);

    if ((now_tick - camera_last_probe_tick) >= CAMERA_REPROBE_PERIOD_MS)
    {
      camera_last_probe_tick = now_tick;
      (void)Camera_Probe();
    }

    return;
  }

  target_status = Camera_ReadColor(CAMERA_TARGET_COLOR_CMD, &target);

  if (target_status == CAMERA_OK)
  {
    camera_consecutive_error_count = 0U;
    camera_read_ok_count++;

    Camera_UpdateColorWatch(CAMERA_TARGET_COLOR_CMD, &target);

    if (target.valid == 0U)
    {
      camera_read_status = CAMERA_NO_OBJECT;
      camera_no_object_count++;
      Camera_MarkColorInvalidButKeepXY(CAMERA_TARGET_COLOR_CMD);
      Camera_ExpireTargetIfNeeded(now_tick);
    }
    else
    {
      camera_read_status = CAMERA_OK;
      Camera_UpdateTargetWatch(CAMERA_TARGET_COLOR_CMD, &target, now_tick);
    }
  }
  else
  {
    camera_read_status = CAMERA_ERROR;
    camera_read_error_count++;
    camera_consecutive_error_count++;

    Camera_MarkColorInvalidButKeepXY(CAMERA_TARGET_COLOR_CMD);
    Camera_ExpireTargetIfNeeded(now_tick);

    if ((now_tick - camera_last_probe_tick) >= CAMERA_REPROBE_PERIOD_MS)
    {
      camera_last_probe_tick = now_tick;
      (void)Camera_Probe();
    }

    Camera_RecoverI2CIfNeeded();
  }
}