#include "gesture_train.h"
#include "usart.h"
#include "mgc3130.h"
#include <stdio.h>
#include <string.h>

/*
 * preprocessed_collector_v3
 *
 * This collector uses the existing preprocessed coordinate stream from mgc3130.c.
 * It does not use the old stroke recognizer as the trigger.
 */
extern volatile uint16_t mgc_ctrl_x;
extern volatile uint16_t mgc_ctrl_y;
extern volatile uint16_t mgc_ctrl_z;
extern volatile uint8_t  mgc_ctrl_fresh;
extern volatile uint8_t  mgc_input_active;
extern volatile uint8_t  mgc_input_event;
extern volatile uint32_t mgc_input_lost_ms;

/* Existing recognizer diagnostics. Output only, not used as trigger. */
extern volatile uint32_t mgc_stroke_event_seq;
extern volatile uint8_t  mgc_stroke_last_dir;
extern volatile uint8_t  mgc_ai_result_dir;
extern volatile uint16_t mgc_ai_score;

#define GT_STATE_IDLE          0U
#define GT_STATE_SETTLE        1U
#define GT_STATE_CAPTURING     2U
#define GT_STATE_WAIT_RELEASE  3U

/* Watch variables. */
volatile uint32_t gesture_train_sample_count = 0U;
volatile uint8_t  gesture_train_done_flag = 0U;
volatile uint8_t  gesture_train_state = GT_STATE_IDLE;
volatile uint8_t  gesture_train_collector_dir = MGC3130_WORK_MODE_NONE;
volatile int32_t  gesture_train_dx = 0;
volatile int32_t  gesture_train_dy = 0;
volatile uint32_t gesture_train_path = 0U;
volatile uint32_t gesture_train_duration_ms = 0U;
volatile uint32_t gesture_train_quiet_ms = 0U;
volatile uint32_t gesture_train_capture_drop_count = 0U;
volatile uint32_t gesture_train_output_count = 0U;
volatile uint32_t gesture_train_invalid_point_count = 0U;
volatile uint32_t gesture_train_buffer_overflow_count = 0U;
volatile uint16_t gesture_train_straightness_permil = 0U;
volatile uint16_t gesture_train_confidence_permil = 0U;
volatile uint32_t gesture_train_motion_step_count = 0U;
volatile uint32_t gesture_train_settle_reject_count = 0U;

static uint8_t gesture_train_header_printed = 0U;
static uint8_t gesture_train_done_printed = 0U;

static uint16_t gt_x_raw[GESTURE_TRAIN_BUFFER_SIZE];
static uint16_t gt_y_raw[GESTURE_TRAIN_BUFFER_SIZE];
static uint16_t gt_z_raw[GESTURE_TRAIN_BUFFER_SIZE];
static uint32_t gt_x_norm[GESTURE_TRAIN_BUFFER_SIZE];
static uint32_t gt_y_norm[GESTURE_TRAIN_BUFFER_SIZE];
static uint32_t gt_tick[GESTURE_TRAIN_BUFFER_SIZE];

static uint32_t gt_enter_tick = 0U;
static uint32_t gt_start_tick = 0U;
static uint32_t gt_last_motion_tick = 0U;
static uint32_t gt_valid_count = 0U;
static uint8_t  gt_has_motion = 0U;

static uint16_t gt_feature_x_start = 0U;
static uint16_t gt_feature_y_start = 0U;
static uint16_t gt_feature_z_start = 0U;
static uint16_t gt_feature_x_end = 0U;
static uint16_t gt_feature_y_end = 0U;
static uint16_t gt_feature_z_end = 0U;

static const char *GestureTrain_LabelName(uint8_t label)
{
    switch (label)
    {
        case GESTURE_TRAIN_LABEL_LEFT:
            return "LEFT";

        case GESTURE_TRAIN_LABEL_RIGHT:
            return "RIGHT";

        case GESTURE_TRAIN_LABEL_UP:
            return "UP";

        case GESTURE_TRAIN_LABEL_DOWN:
            return "DOWN";

        case GESTURE_TRAIN_LABEL_NONE:
        default:
            return "NONE";
    }
}

static uint32_t GT_ScaleX(uint16_t x)
{
    return (((uint32_t)x) * GESTURE_TRAIN_X_SCALE_Q10) / 1024U;
}

static uint32_t GT_ScaleY(uint16_t y)
{
    return (((uint32_t)y) * GESTURE_TRAIN_Y_SCALE_Q10) / 1024U;
}

static int32_t GT_Abs32(int32_t value)
{
    return (value < 0) ? -value : value;
}

static uint8_t GT_IsPointValid(uint16_t x, uint16_t y, uint16_t z)
{
#if (GESTURE_TRAIN_USE_SANITY_REJECT != 0U)
    if ((x <= GESTURE_TRAIN_AXIS_MIN_VALID) || (x >= GESTURE_TRAIN_AXIS_MAX_VALID))
    {
        return 0U;
    }

    if ((y <= GESTURE_TRAIN_AXIS_MIN_VALID) || (y >= GESTURE_TRAIN_AXIS_MAX_VALID))
    {
        return 0U;
    }

    if ((z < GESTURE_TRAIN_Z_MIN_VALID) || (z > GESTURE_TRAIN_Z_MAX_VALID))
    {
        return 0U;
    }
#else
    (void)x;
    (void)y;
    (void)z;
#endif

    return 1U;
}

static uint32_t GT_Step(uint32_t x1, uint32_t y1, uint32_t x2, uint32_t y2)
{
    return (uint32_t)GT_Abs32((int32_t)x2 - (int32_t)x1) +
           (uint32_t)GT_Abs32((int32_t)y2 - (int32_t)y1);
}

static uint8_t GT_DirFromDelta(int32_t dx, int32_t dy)
{
    uint32_t abs_dx;
    uint32_t abs_dy;

    abs_dx = (uint32_t)GT_Abs32(dx);
    abs_dy = (uint32_t)GT_Abs32(dy);

    if ((abs_dx == 0U) && (abs_dy == 0U))
    {
        return MGC3130_WORK_MODE_NONE;
    }

    if (abs_dx >= abs_dy)
    {
        return (dx >= 0) ? MGC3130_WORK_MODE_RIGHT : MGC3130_WORK_MODE_LEFT;
    }

    return (dy >= 0) ? MGC3130_WORK_MODE_UP : MGC3130_WORK_MODE_DOWN;
}

static uint8_t GT_WindowMean(uint32_t start_index,
                             uint32_t end_index,
                             uint32_t *x_norm_out,
                             uint32_t *y_norm_out,
                             uint16_t *x_raw_out,
                             uint16_t *y_raw_out,
                             uint16_t *z_raw_out,
                             uint32_t *tick_out)
{
    uint32_t sxn;
    uint32_t syn;
    uint32_t sxr;
    uint32_t syr;
    uint32_t szr;
    uint32_t stk;
    uint32_t count;
    uint32_t i;

    if (gt_valid_count == 0U)
    {
        return 0U;
    }

    if (start_index >= gt_valid_count)
    {
        return 0U;
    }

    if (end_index >= gt_valid_count)
    {
        end_index = gt_valid_count - 1U;
    }

    if (end_index < start_index)
    {
        return 0U;
    }

    sxn = 0U;
    syn = 0U;
    sxr = 0U;
    syr = 0U;
    szr = 0U;
    stk = 0U;
    count = 0U;

    for (i = start_index; i <= end_index; i++)
    {
        sxn += gt_x_norm[i];
        syn += gt_y_norm[i];
        sxr += gt_x_raw[i];
        syr += gt_y_raw[i];
        szr += gt_z_raw[i];
        stk += gt_tick[i];
        count++;
    }

    if (count == 0U)
    {
        return 0U;
    }

    if (x_norm_out != 0)
    {
        *x_norm_out = sxn / count;
    }

    if (y_norm_out != 0)
    {
        *y_norm_out = syn / count;
    }

    if (x_raw_out != 0)
    {
        *x_raw_out = (uint16_t)(sxr / count);
    }

    if (y_raw_out != 0)
    {
        *y_raw_out = (uint16_t)(syr / count);
    }

    if (z_raw_out != 0)
    {
        *z_raw_out = (uint16_t)(szr / count);
    }

    if (tick_out != 0)
    {
        *tick_out = stk / count;
    }

    return 1U;
}

void GestureTrain_PrintText(const char *text)
{
#if (GESTURE_TRAIN_ENABLE != 0U)
    size_t len;

    if (text == NULL)
    {
        return;
    }

    len = strlen(text);

    if (len == 0U)
    {
        return;
    }

    HAL_UART_Transmit(&huart1, (uint8_t *)text, (uint16_t)len, 100U);
#else
    (void)text;
#endif
}

void GestureTrain_PrintHeader(void)
{
#if (GESTURE_TRAIN_ENABLE != 0U)
    GestureTrain_PrintText("sample_id,label,collector_dir,old_stroke_dir,old_ai_result,dx,dy,abs_dx,abs_dy,major,minor,path,duration,speed,confidence,straightness,x_start,y_start,z_start,x_end,y_end,z_end,samples,motion_steps,drop_count,old_stroke_seq,old_ai_score\r\n");
#endif
}

void GestureTrain_Init(void)
{
#if (GESTURE_TRAIN_ENABLE != 0U)
    char line[260];
    int n;

    gesture_train_sample_count = 0U;
    gesture_train_done_flag = 0U;
    gesture_train_state = GT_STATE_IDLE;
    gesture_train_collector_dir = MGC3130_WORK_MODE_NONE;
    gesture_train_dx = 0;
    gesture_train_dy = 0;
    gesture_train_path = 0U;
    gesture_train_duration_ms = 0U;
    gesture_train_quiet_ms = 0U;
    gesture_train_capture_drop_count = 0U;
    gesture_train_output_count = 0U;
    gesture_train_invalid_point_count = 0U;
    gesture_train_buffer_overflow_count = 0U;
    gesture_train_straightness_permil = 0U;
    gesture_train_confidence_permil = 0U;
    gesture_train_motion_step_count = 0U;
    gesture_train_settle_reject_count = 0U;
    gesture_train_header_printed = 0U;
    gesture_train_done_printed = 0U;

#if (GESTURE_TRAIN_BOOT_TEST_ENABLE != 0U)
    GestureTrain_PrintText("\r\n# gesture_train_boot: USART1_TX active, baud=115200, format=8N1\r\n");

    n = snprintf(line,
                 sizeof(line),
                 "# output_policy=preprocessed_collector_v3,use_mgc3130_preprocessed_coords,relaxed_segment,target=%lu,label=%s,pin=PB14_USART1_TX_to_CH340_RXD\r\n",
                 (unsigned long)GESTURE_TRAIN_TARGET_COUNT,
                 GestureTrain_LabelName((uint8_t)GESTURE_TRAIN_LABEL));

    if ((n > 0) && (n < (int)sizeof(line)))
    {
        GestureTrain_PrintText(line);
    }
#endif

#if (GESTURE_TRAIN_PRINT_HEADER != 0U)
    GestureTrain_PrintHeader();
    gesture_train_header_printed = 1U;
#endif
#endif
}

static void GT_ResetBuffer(void)
{
    gt_enter_tick = 0U;
    gt_start_tick = 0U;
    gt_last_motion_tick = 0U;
    gt_valid_count = 0U;
    gt_has_motion = 0U;

    gesture_train_dx = 0;
    gesture_train_dy = 0;
    gesture_train_path = 0U;
    gesture_train_duration_ms = 0U;
    gesture_train_quiet_ms = 0U;
    gesture_train_collector_dir = MGC3130_WORK_MODE_NONE;
    gesture_train_straightness_permil = 0U;
    gesture_train_confidence_permil = 0U;
    gesture_train_invalid_point_count = 0U;
    gesture_train_motion_step_count = 0U;
}

static void GT_BeginSettle(uint32_t now_tick)
{
    GT_ResetBuffer();
    gt_enter_tick = now_tick;
    gesture_train_state = GT_STATE_SETTLE;
}

static void GT_StartCapture(uint32_t now_tick)
{
    gt_start_tick = now_tick;
    gt_last_motion_tick = now_tick;
    gt_valid_count = 0U;
    gt_has_motion = 0U;
    gesture_train_path = 0U;
    gesture_train_motion_step_count = 0U;
    gesture_train_state = GT_STATE_CAPTURING;
}

static void GT_AppendCurrentPoint(uint32_t now_tick)
{
    uint16_t x;
    uint16_t y;
    uint16_t z;
    uint32_t xn;
    uint32_t yn;
    uint32_t step;

    x = mgc_ctrl_x;
    y = mgc_ctrl_y;
    z = mgc_ctrl_z;

    if (GT_IsPointValid(x, y, z) == 0U)
    {
        gesture_train_invalid_point_count++;
        return;
    }

    xn = GT_ScaleX(x);
    yn = GT_ScaleY(y);

    if (gt_valid_count > 0U)
    {
        step = GT_Step(gt_x_norm[gt_valid_count - 1U],
                       gt_y_norm[gt_valid_count - 1U],
                       xn,
                       yn);

        gesture_train_path += step;

        if (step >= GESTURE_TRAIN_STEP_MOTION_TH)
        {
            gt_last_motion_tick = now_tick;
            gt_has_motion = 1U;
            gesture_train_motion_step_count++;
        }
    }
    else
    {
        gt_start_tick = now_tick;
        gt_last_motion_tick = now_tick;
    }

    if (gt_valid_count >= GESTURE_TRAIN_BUFFER_SIZE)
    {
        gesture_train_buffer_overflow_count++;
        return;
    }

    gt_x_raw[gt_valid_count] = x;
    gt_y_raw[gt_valid_count] = y;
    gt_z_raw[gt_valid_count] = z;
    gt_x_norm[gt_valid_count] = xn;
    gt_y_norm[gt_valid_count] = yn;
    gt_tick[gt_valid_count] = now_tick;
    gt_valid_count++;
}

static uint8_t GT_BuildFeature(uint32_t *abs_dx_out,
                               uint32_t *abs_dy_out,
                               uint32_t *major_out,
                               uint32_t *minor_out,
                               uint32_t *path_out,
                               uint32_t *duration_out,
                               uint32_t *speed_out,
                               uint16_t *confidence_out,
                               uint16_t *straightness_out)
{
    uint32_t start_end_index;
    uint32_t end_start_index;
    uint32_t start_xn;
    uint32_t start_yn;
    uint32_t end_xn;
    uint32_t end_yn;
    uint32_t start_tick_mean;
    uint32_t end_tick_mean;
    uint32_t abs_dx;
    uint32_t abs_dy;
    uint32_t major;
    uint32_t minor;
    uint32_t path;
    uint32_t duration;
    uint32_t speed;
    uint16_t confidence;
    uint16_t straightness;
    uint32_t min_major;

    if (gt_valid_count < GESTURE_TRAIN_MIN_SAMPLE_COUNT)
    {
        return 0U;
    }

    if ((gt_has_motion == 0U) && ((uint8_t)GESTURE_TRAIN_LABEL != GESTURE_TRAIN_LABEL_NONE))
    {
        return 0U;
    }

    start_end_index = GESTURE_TRAIN_AVG_WINDOW - 1U;
    if (start_end_index >= gt_valid_count)
    {
        start_end_index = gt_valid_count - 1U;
    }

    if (gt_valid_count > GESTURE_TRAIN_AVG_WINDOW)
    {
        end_start_index = gt_valid_count - GESTURE_TRAIN_AVG_WINDOW;
    }
    else
    {
        end_start_index = 0U;
    }

    if (GT_WindowMean(0U,
                      start_end_index,
                      &start_xn,
                      &start_yn,
                      &gt_feature_x_start,
                      &gt_feature_y_start,
                      &gt_feature_z_start,
                      &start_tick_mean) == 0U)
    {
        return 0U;
    }

    if (GT_WindowMean(end_start_index,
                      gt_valid_count - 1U,
                      &end_xn,
                      &end_yn,
                      &gt_feature_x_end,
                      &gt_feature_y_end,
                      &gt_feature_z_end,
                      &end_tick_mean) == 0U)
    {
        return 0U;
    }

    gesture_train_dx = (int32_t)end_xn - (int32_t)start_xn;
    gesture_train_dy = (int32_t)end_yn - (int32_t)start_yn;

    abs_dx = (uint32_t)GT_Abs32(gesture_train_dx);
    abs_dy = (uint32_t)GT_Abs32(gesture_train_dy);

    if (abs_dx >= abs_dy)
    {
        major = abs_dx;
        minor = abs_dy;
    }
    else
    {
        major = abs_dy;
        minor = abs_dx;
    }

    if ((uint8_t)GESTURE_TRAIN_LABEL == GESTURE_TRAIN_LABEL_NONE)
    {
        min_major = GESTURE_TRAIN_MIN_MAJOR_NONE;
    }
    else
    {
        min_major = GESTURE_TRAIN_MIN_MAJOR_DIRECTION;
    }

    if (major < min_major)
    {
        return 0U;
    }

    path = gesture_train_path;
    if (path < major)
    {
        path = major;
    }

    if (end_tick_mean > start_tick_mean)
    {
        duration = end_tick_mean - start_tick_mean;
    }
    else
    {
        duration = gt_tick[gt_valid_count - 1U] - gt_tick[0U];
    }

    if (duration == 0U)
    {
        duration = 1U;
    }

    if (duration < GESTURE_TRAIN_MIN_DURATION_MS)
    {
        return 0U;
    }

    speed = (major * 1000U) / duration;
    confidence = (uint16_t)((major * 1000U) / (major + minor + 1U));
    straightness = (uint16_t)((major * 1000U) / (path + 1U));

    gesture_train_collector_dir = GT_DirFromDelta(gesture_train_dx, gesture_train_dy);
    gesture_train_duration_ms = duration;
    gesture_train_confidence_permil = confidence;
    gesture_train_straightness_permil = straightness;

    if (abs_dx_out != 0)
    {
        *abs_dx_out = abs_dx;
    }

    if (abs_dy_out != 0)
    {
        *abs_dy_out = abs_dy;
    }

    if (major_out != 0)
    {
        *major_out = major;
    }

    if (minor_out != 0)
    {
        *minor_out = minor;
    }

    if (path_out != 0)
    {
        *path_out = path;
    }

    if (duration_out != 0)
    {
        *duration_out = duration;
    }

    if (speed_out != 0)
    {
        *speed_out = speed;
    }

    if (confidence_out != 0)
    {
        *confidence_out = confidence;
    }

    if (straightness_out != 0)
    {
        *straightness_out = straightness;
    }

    return 1U;
}

static void GT_PrintDoneIfNeeded(void)
{
    char line[120];
    int n;

    if ((gesture_train_sample_count >= GESTURE_TRAIN_TARGET_COUNT) &&
        (gesture_train_done_printed == 0U))
    {
        gesture_train_done_flag = 1U;

        n = snprintf(line,
                     sizeof(line),
                     "# gesture_train_done,label=%s,count=%lu\r\n",
                     GestureTrain_LabelName((uint8_t)GESTURE_TRAIN_LABEL),
                     (unsigned long)gesture_train_sample_count);

        if ((n > 0) && (n < (int)sizeof(line)))
        {
            GestureTrain_PrintText(line);
        }

        gesture_train_done_printed = 1U;
    }
}

static void GT_FinalizeCapture(void)
{
    uint32_t abs_dx;
    uint32_t abs_dy;
    uint32_t major;
    uint32_t minor;
    uint32_t path;
    uint32_t duration;
    uint32_t speed;
    uint16_t confidence;
    uint16_t straightness;
    char line[420];
    int n;

    if (gesture_train_sample_count >= GESTURE_TRAIN_TARGET_COUNT)
    {
        GT_PrintDoneIfNeeded();
        gesture_train_state = GT_STATE_WAIT_RELEASE;
        return;
    }

    if (GT_BuildFeature(&abs_dx,
                        &abs_dy,
                        &major,
                        &minor,
                        &path,
                        &duration,
                        &speed,
                        &confidence,
                        &straightness) == 0U)
    {
        gesture_train_capture_drop_count++;
        gesture_train_state = GT_STATE_WAIT_RELEASE;
        return;
    }

    gesture_train_sample_count++;
    gesture_train_output_count++;

    n = snprintf(line,
                 sizeof(line),
                 "%lu,%s,%u,%u,%u,%ld,%ld,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%u,%u,%u,%u,%u,%u,%u,%u,%lu,%lu,%lu,%lu,%u\r\n",
                 (unsigned long)gesture_train_sample_count,
                 GestureTrain_LabelName((uint8_t)GESTURE_TRAIN_LABEL),
                 (unsigned int)gesture_train_collector_dir,
                 (unsigned int)mgc_stroke_last_dir,
                 (unsigned int)mgc_ai_result_dir,
                 (long)gesture_train_dx,
                 (long)gesture_train_dy,
                 (unsigned long)abs_dx,
                 (unsigned long)abs_dy,
                 (unsigned long)major,
                 (unsigned long)minor,
                 (unsigned long)path,
                 (unsigned long)duration,
                 (unsigned long)speed,
                 (unsigned int)confidence,
                 (unsigned int)straightness,
                 (unsigned int)gt_feature_x_start,
                 (unsigned int)gt_feature_y_start,
                 (unsigned int)gt_feature_z_start,
                 (unsigned int)gt_feature_x_end,
                 (unsigned int)gt_feature_y_end,
                 (unsigned int)gt_feature_z_end,
                 (unsigned long)gt_valid_count,
                 (unsigned long)gesture_train_motion_step_count,
                 (unsigned long)gesture_train_capture_drop_count,
                 (unsigned long)mgc_stroke_event_seq,
                 (unsigned int)mgc_ai_score);

    if ((n > 0) && (n < (int)sizeof(line)))
    {
        GestureTrain_PrintText(line);
    }

    GT_PrintDoneIfNeeded();
    gesture_train_state = GT_STATE_WAIT_RELEASE;
}

void GestureTrain_Task(void)
{
#if (GESTURE_TRAIN_ENABLE != 0U)
    uint32_t now_tick;
    uint8_t need_finalize;

    if (gesture_train_header_printed == 0U)
    {
        GestureTrain_PrintHeader();
        gesture_train_header_printed = 1U;
    }

    if (gesture_train_sample_count >= GESTURE_TRAIN_TARGET_COUNT)
    {
        GT_PrintDoneIfNeeded();
        return;
    }

    now_tick = HAL_GetTick();

    if (gesture_train_state == GT_STATE_IDLE)
    {
        if ((mgc_input_active != 0U) && (mgc_ctrl_fresh != 0U))
        {
            GT_BeginSettle(now_tick);
        }

        return;
    }

    if (gesture_train_state == GT_STATE_SETTLE)
    {
        if (mgc_input_active == 0U)
        {
            gesture_train_settle_reject_count++;
            GT_ResetBuffer();
            gesture_train_state = GT_STATE_IDLE;
            return;
        }

        if ((now_tick - gt_enter_tick) >= GESTURE_TRAIN_ENTER_SETTLE_MS)
        {
            if (mgc_ctrl_fresh != 0U)
            {
                GT_StartCapture(now_tick);
                GT_AppendCurrentPoint(now_tick);
            }
        }

        return;
    }

    if (gesture_train_state == GT_STATE_CAPTURING)
    {
        if (mgc_ctrl_fresh != 0U)
        {
            GT_AppendCurrentPoint(now_tick);
        }

        if (gt_has_motion != 0U)
        {
            gesture_train_quiet_ms = now_tick - gt_last_motion_tick;
        }
        else
        {
            gesture_train_quiet_ms = 0U;
        }

        need_finalize = 0U;

        if (mgc_input_active == 0U)
        {
            need_finalize = 1U;
        }
        else if (mgc_input_event == MGC3130_INPUT_EVENT_LEAVE)
        {
            need_finalize = 1U;
        }
        else if (mgc_input_lost_ms > 0U)
        {
            need_finalize = 1U;
        }
        else if ((gt_has_motion != 0U) &&
                 (gesture_train_quiet_ms >= GESTURE_TRAIN_QUIET_END_MS))
        {
            need_finalize = 1U;
        }
        else if ((now_tick - gt_start_tick) >= GESTURE_TRAIN_MAX_CAPTURE_MS)
        {
            need_finalize = 1U;
        }
        else
        {
            need_finalize = 0U;
        }

        if (need_finalize != 0U)
        {
            GT_FinalizeCapture();
        }

        return;
    }

    if (gesture_train_state == GT_STATE_WAIT_RELEASE)
    {
#if (GESTURE_TRAIN_WAIT_RELEASE_AFTER_OUT != 0U)
        if (mgc_input_active == 0U)
        {
            GT_ResetBuffer();
            gesture_train_state = GT_STATE_IDLE;
        }
#else
        if ((mgc_input_active != 0U) && (mgc_ctrl_fresh != 0U))
        {
            GT_BeginSettle(now_tick);
        }
        else if (mgc_input_active == 0U)
        {
            GT_ResetBuffer();
            gesture_train_state = GT_STATE_IDLE;
        }
#endif
        return;
    }

    gesture_train_state = GT_STATE_IDLE;
#endif
}