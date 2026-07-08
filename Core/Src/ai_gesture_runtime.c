#include "ai_gesture_runtime.h"
#include "ai_gesture_model.h"
#include "mgc3130.h"

/* Existing preprocessed coordinate stream from mgc3130.c. */
extern volatile uint16_t mgc_ctrl_x;
extern volatile uint16_t mgc_ctrl_y;
extern volatile uint16_t mgc_ctrl_z;
extern volatile uint8_t  mgc_ctrl_fresh;
extern volatile uint8_t  mgc_input_active;
extern volatile uint8_t  mgc_input_event;
extern volatile uint32_t mgc_input_lost_ms;

/* Existing stroke/work-mode variables. AI result is injected here. */
extern volatile uint32_t mgc_stroke_event_seq;
extern volatile uint8_t  mgc_stroke_last_dir;
extern volatile uint8_t  mgc_stroke_note;
extern volatile uint8_t  mgc_stroke_velocity;
extern volatile uint8_t  mgc_stroke_changed_flag;

extern volatile uint8_t  mgc_work_mode;
extern volatile uint8_t  mgc_work_mode_changed_flag;
extern volatile uint32_t mgc_work_mode_event_seq;
extern volatile int32_t  mgc_work_dx;
extern volatile int32_t  mgc_work_dy;
extern volatile uint16_t mgc_work_from_x;
extern volatile uint16_t mgc_work_from_y;
extern volatile uint16_t mgc_work_to_x;
extern volatile uint16_t mgc_work_to_y;

#define AI_RT_STATE_IDLE           0U
#define AI_RT_STATE_SETTLE         1U
#define AI_RT_STATE_CAPTURING      2U
#define AI_RT_STATE_WAIT_RELEASE   3U

/* Keep the same segmentation and scaling policy as preprocessed_collector_v3. */
#define AI_RT_X_SCALE_Q10          1024U
#define AI_RT_Y_SCALE_Q10          1850U
#define AI_RT_BUFFER_SIZE          180U
#define AI_RT_ENTER_SETTLE_MS      70U
#define AI_RT_MIN_SAMPLE_COUNT     4U
#define AI_RT_MIN_DURATION_MS      30U
#define AI_RT_MIN_MAJOR            2600U
#define AI_RT_STEP_MOTION_TH       300U
#define AI_RT_QUIET_END_MS         120U
#define AI_RT_MAX_CAPTURE_MS       1200U
#define AI_RT_AVG_WINDOW           3U

/* The generated model currently has no NONE class. Use confidence gate only. */
#define AI_RT_MIN_MODEL_CONF_PERMIL 350U

volatile uint8_t  ai_rt_state = AI_RT_STATE_IDLE;
volatile uint8_t  ai_rt_dir = AI_GESTURE_NONE;
volatile uint8_t  ai_rt_changed_flag = 0U;
volatile uint32_t ai_rt_event_seq = 0U;
volatile uint32_t ai_rt_accept_count = 0U;
volatile uint32_t ai_rt_drop_count = 0U;
volatile uint32_t ai_rt_low_confidence_count = 0U;
volatile uint16_t ai_rt_confidence_permil = 0U;

volatile int32_t  ai_rt_dx = 0;
volatile int32_t  ai_rt_dy = 0;
volatile uint32_t ai_rt_abs_dx = 0U;
volatile uint32_t ai_rt_abs_dy = 0U;
volatile uint32_t ai_rt_major = 0U;
volatile uint32_t ai_rt_minor = 0U;
volatile uint32_t ai_rt_path = 0U;
volatile uint32_t ai_rt_duration = 0U;
volatile uint32_t ai_rt_speed = 0U;
volatile uint16_t ai_rt_feature_confidence = 0U;
volatile uint16_t ai_rt_straightness = 0U;
volatile uint16_t ai_rt_x_start = 0U;
volatile uint16_t ai_rt_y_start = 0U;
volatile uint16_t ai_rt_z_start = 0U;
volatile uint16_t ai_rt_x_end = 0U;
volatile uint16_t ai_rt_y_end = 0U;
volatile uint16_t ai_rt_z_end = 0U;
volatile uint32_t ai_rt_samples = 0U;
volatile uint32_t ai_rt_motion_steps = 0U;

static uint16_t rt_x_raw[AI_RT_BUFFER_SIZE];
static uint16_t rt_y_raw[AI_RT_BUFFER_SIZE];
static uint16_t rt_z_raw[AI_RT_BUFFER_SIZE];
static uint32_t rt_x_norm[AI_RT_BUFFER_SIZE];
static uint32_t rt_y_norm[AI_RT_BUFFER_SIZE];
static uint32_t rt_tick[AI_RT_BUFFER_SIZE];

static uint32_t rt_enter_tick = 0U;
static uint32_t rt_start_tick = 0U;
static uint32_t rt_last_motion_tick = 0U;
static uint32_t rt_valid_count = 0U;
static uint8_t  rt_has_motion = 0U;

static int32_t AI_RT_Abs32(int32_t value)
{
    return (value < 0) ? -value : value;
}

static uint32_t AI_RT_ScaleX(uint16_t x)
{
    return (((uint32_t)x) * AI_RT_X_SCALE_Q10) / 1024U;
}

static uint32_t AI_RT_ScaleY(uint16_t y)
{
    return (((uint32_t)y) * AI_RT_Y_SCALE_Q10) / 1024U;
}

static uint32_t AI_RT_Step(uint32_t x1, uint32_t y1, uint32_t x2, uint32_t y2)
{
    return (uint32_t)AI_RT_Abs32((int32_t)x2 - (int32_t)x1) +
           (uint32_t)AI_RT_Abs32((int32_t)y2 - (int32_t)y1);
}

static void AI_RT_ResetBuffer(void)
{
    rt_enter_tick = 0U;
    rt_start_tick = 0U;
    rt_last_motion_tick = 0U;
    rt_valid_count = 0U;
    rt_has_motion = 0U;

    ai_rt_dx = 0;
    ai_rt_dy = 0;
    ai_rt_abs_dx = 0U;
    ai_rt_abs_dy = 0U;
    ai_rt_major = 0U;
    ai_rt_minor = 0U;
    ai_rt_path = 0U;
    ai_rt_duration = 0U;
    ai_rt_speed = 0U;
    ai_rt_feature_confidence = 0U;
    ai_rt_straightness = 0U;
    ai_rt_samples = 0U;
    ai_rt_motion_steps = 0U;
}

static void AI_RT_BeginSettle(uint32_t now_tick)
{
    AI_RT_ResetBuffer();
    rt_enter_tick = now_tick;
    ai_rt_state = AI_RT_STATE_SETTLE;
}

static void AI_RT_StartCapture(uint32_t now_tick)
{
    rt_start_tick = now_tick;
    rt_last_motion_tick = now_tick;
    rt_valid_count = 0U;
    rt_has_motion = 0U;
    ai_rt_path = 0U;
    ai_rt_motion_steps = 0U;
    ai_rt_state = AI_RT_STATE_CAPTURING;
}

static void AI_RT_AppendCurrentPoint(uint32_t now_tick)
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

    xn = AI_RT_ScaleX(x);
    yn = AI_RT_ScaleY(y);

    if (rt_valid_count > 0U)
    {
        step = AI_RT_Step(rt_x_norm[rt_valid_count - 1U],
                          rt_y_norm[rt_valid_count - 1U],
                          xn,
                          yn);

        ai_rt_path += step;

        if (step >= AI_RT_STEP_MOTION_TH)
        {
            rt_last_motion_tick = now_tick;
            rt_has_motion = 1U;
            ai_rt_motion_steps++;
        }
    }
    else
    {
        rt_start_tick = now_tick;
        rt_last_motion_tick = now_tick;
    }

    if (rt_valid_count >= AI_RT_BUFFER_SIZE)
    {
        ai_rt_drop_count++;
        return;
    }

    rt_x_raw[rt_valid_count] = x;
    rt_y_raw[rt_valid_count] = y;
    rt_z_raw[rt_valid_count] = z;
    rt_x_norm[rt_valid_count] = xn;
    rt_y_norm[rt_valid_count] = yn;
    rt_tick[rt_valid_count] = now_tick;
    rt_valid_count++;
}

static uint8_t AI_RT_WindowMean(uint32_t start_index,
                                uint32_t end_index,
                                uint32_t *x_norm_out,
                                uint32_t *y_norm_out,
                                uint16_t *x_raw_out,
                                uint16_t *y_raw_out,
                                uint16_t *z_raw_out,
                                uint32_t *tick_out)
{
    uint32_t sxn = 0U;
    uint32_t syn = 0U;
    uint32_t sxr = 0U;
    uint32_t syr = 0U;
    uint32_t szr = 0U;
    uint32_t stk = 0U;
    uint32_t count = 0U;
    uint32_t i;

    if (rt_valid_count == 0U || start_index >= rt_valid_count)
    {
        return 0U;
    }

    if (end_index >= rt_valid_count)
    {
        end_index = rt_valid_count - 1U;
    }

    if (end_index < start_index)
    {
        return 0U;
    }

    for (i = start_index; i <= end_index; i++)
    {
        sxn += rt_x_norm[i];
        syn += rt_y_norm[i];
        sxr += rt_x_raw[i];
        syr += rt_y_raw[i];
        szr += rt_z_raw[i];
        stk += rt_tick[i];
        count++;
    }

    if (count == 0U)
    {
        return 0U;
    }

    if (x_norm_out != 0) { *x_norm_out = sxn / count; }
    if (y_norm_out != 0) { *y_norm_out = syn / count; }
    if (x_raw_out != 0)  { *x_raw_out = (uint16_t)(sxr / count); }
    if (y_raw_out != 0)  { *y_raw_out = (uint16_t)(syr / count); }
    if (z_raw_out != 0)  { *z_raw_out = (uint16_t)(szr / count); }
    if (tick_out != 0)   { *tick_out = stk / count; }

    return 1U;
}

static uint8_t AI_RT_BuildFeature(void)
{
    uint32_t start_end_index;
    uint32_t end_start_index;
    uint32_t start_xn;
    uint32_t start_yn;
    uint32_t end_xn;
    uint32_t end_yn;
    uint32_t start_tick_mean;
    uint32_t end_tick_mean;
    uint32_t duration;
    uint32_t path;
    uint16_t x_start_raw;
    uint16_t y_start_raw;
    uint16_t z_start_raw;
    uint16_t x_end_raw;
    uint16_t y_end_raw;
    uint16_t z_end_raw;

    if (rt_valid_count < AI_RT_MIN_SAMPLE_COUNT)
    {
        return 0U;
    }

    if (rt_has_motion == 0U)
    {
        return 0U;
    }

    start_end_index = AI_RT_AVG_WINDOW - 1U;
    if (start_end_index >= rt_valid_count)
    {
        start_end_index = rt_valid_count - 1U;
    }

    if (rt_valid_count > AI_RT_AVG_WINDOW)
    {
        end_start_index = rt_valid_count - AI_RT_AVG_WINDOW;
    }
    else
    {
        end_start_index = 0U;
    }

    if (AI_RT_WindowMean(0U,
                         start_end_index,
                         &start_xn,
                         &start_yn,
                         &x_start_raw,
                         &y_start_raw,
                         &z_start_raw,
                         &start_tick_mean) == 0U)
    {
        return 0U;
    }

    if (AI_RT_WindowMean(end_start_index,
                         rt_valid_count - 1U,
                         &end_xn,
                         &end_yn,
                         &x_end_raw,
                         &y_end_raw,
                         &z_end_raw,
                         &end_tick_mean) == 0U)
    {
        return 0U;
    }

    ai_rt_x_start = x_start_raw;
    ai_rt_y_start = y_start_raw;
    ai_rt_z_start = z_start_raw;
    ai_rt_x_end = x_end_raw;
    ai_rt_y_end = y_end_raw;
    ai_rt_z_end = z_end_raw;

    ai_rt_dx = (int32_t)end_xn - (int32_t)start_xn;
    ai_rt_dy = (int32_t)end_yn - (int32_t)start_yn;

    ai_rt_abs_dx = (uint32_t)AI_RT_Abs32(ai_rt_dx);
    ai_rt_abs_dy = (uint32_t)AI_RT_Abs32(ai_rt_dy);

    if (ai_rt_abs_dx >= ai_rt_abs_dy)
    {
        ai_rt_major = ai_rt_abs_dx;
        ai_rt_minor = ai_rt_abs_dy;
    }
    else
    {
        ai_rt_major = ai_rt_abs_dy;
        ai_rt_minor = ai_rt_abs_dx;
    }

    if (ai_rt_major < AI_RT_MIN_MAJOR)
    {
        return 0U;
    }

    path = ai_rt_path;
    if (path < ai_rt_major)
    {
        path = ai_rt_major;
    }
    ai_rt_path = path;

    if (end_tick_mean > start_tick_mean)
    {
        duration = end_tick_mean - start_tick_mean;
    }
    else
    {
        duration = rt_tick[rt_valid_count - 1U] - rt_tick[0U];
    }

    if (duration == 0U)
    {
        duration = 1U;
    }

    if (duration < AI_RT_MIN_DURATION_MS)
    {
        return 0U;
    }

    ai_rt_duration = duration;
    ai_rt_speed = (ai_rt_major * 1000U) / duration;
    ai_rt_feature_confidence = (uint16_t)((ai_rt_major * 1000U) / (ai_rt_major + ai_rt_minor + 1U));
    ai_rt_straightness = (uint16_t)((ai_rt_major * 1000U) / (ai_rt_path + 1U));
    ai_rt_samples = rt_valid_count;

    return 1U;
}

static uint8_t AI_RT_VelocityFromConfidence(uint16_t confidence_permil)
{
    uint32_t v;

    v = 70U + (((uint32_t)confidence_permil) * 50U) / 1000U;

    if (v < 60U)  { v = 60U; }
    if (v > 120U) { v = 120U; }

    return (uint8_t)v;
}

static void AI_RT_InjectResultToMGC(uint8_t dir)
{
    mgc_stroke_last_dir = dir;
    mgc_stroke_note = 0U;
    mgc_stroke_velocity = AI_RT_VelocityFromConfidence(ai_rt_confidence_permil);
    mgc_stroke_changed_flag = 1U;
    mgc_stroke_event_seq++;

    mgc_work_mode = dir;
    mgc_work_mode_changed_flag = 1U;
    mgc_work_mode_event_seq++;
    mgc_work_dx = ai_rt_dx;
    mgc_work_dy = ai_rt_dy;
    mgc_work_from_x = ai_rt_x_start;
    mgc_work_from_y = ai_rt_y_start;
    mgc_work_to_x = ai_rt_x_end;
    mgc_work_to_y = ai_rt_y_end;
}

static void AI_RT_FinalizeCapture(void)
{
    GestureFeatures features;
    float confidence_float = 0.0f;
    int result;

    if (AI_RT_BuildFeature() == 0U)
    {
        ai_rt_drop_count++;
        ai_rt_state = AI_RT_STATE_WAIT_RELEASE;
        return;
    }

    /*
     * drop_count in the training CSV was a collection-session counter.
     * During long runtime it would grow out of training range, so the model
     * input is fixed to 0 here. The real runtime drop count is still exposed
     * in ai_rt_drop_count for Watch/debug.
     */
    ai_gesture_init_features(&features,
                             ai_rt_dx,
                             ai_rt_dy,
                             (int32_t)ai_rt_abs_dx,
                             (int32_t)ai_rt_abs_dy,
                             (int32_t)ai_rt_major,
                             (int32_t)ai_rt_minor,
                             (int32_t)ai_rt_path,
                             (int32_t)ai_rt_duration,
                             (int32_t)ai_rt_speed,
                             (int32_t)ai_rt_feature_confidence,
                             (int32_t)ai_rt_straightness,
                             (int32_t)ai_rt_x_start,
                             (int32_t)ai_rt_y_start,
                             (int32_t)ai_rt_z_start,
                             (int32_t)ai_rt_x_end,
                             (int32_t)ai_rt_y_end,
                             (int32_t)ai_rt_z_end,
                             (int32_t)ai_rt_samples,
                             (int32_t)ai_rt_motion_steps,
                             0);

    result = ai_gesture_classify_with_confidence(&features, &confidence_float);

    if (confidence_float < 0.0f)
    {
        confidence_float = 0.0f;
    }
    else if (confidence_float > 1.0f)
    {
        confidence_float = 1.0f;
    }
    else
    {
        /* keep value */
    }

    ai_rt_confidence_permil = (uint16_t)(confidence_float * 1000.0f);

    if ((result < (int)AI_GESTURE_UP) || (result > (int)AI_GESTURE_LEFT))
    {
        ai_rt_dir = AI_GESTURE_NONE;
        ai_rt_drop_count++;
        ai_rt_state = AI_RT_STATE_WAIT_RELEASE;
        return;
    }

    if (ai_rt_confidence_permil < AI_RT_MIN_MODEL_CONF_PERMIL)
    {
        ai_rt_dir = (uint8_t)result;
        ai_rt_low_confidence_count++;
        ai_rt_state = AI_RT_STATE_WAIT_RELEASE;
        return;
    }

    ai_rt_dir = (uint8_t)result;
    ai_rt_changed_flag = 1U;
    ai_rt_event_seq++;
    ai_rt_accept_count++;

    AI_RT_InjectResultToMGC(ai_rt_dir);

    ai_rt_state = AI_RT_STATE_WAIT_RELEASE;
}

void AI_GestureRuntime_Init(void)
{
#if (AI_GESTURE_RUNTIME_ENABLE != 0U)
    ai_rt_state = AI_RT_STATE_IDLE;
    ai_rt_dir = AI_GESTURE_NONE;
    ai_rt_changed_flag = 0U;
    ai_rt_event_seq = 0U;
    ai_rt_accept_count = 0U;
    ai_rt_drop_count = 0U;
    ai_rt_low_confidence_count = 0U;
    ai_rt_confidence_permil = 0U;
    AI_RT_ResetBuffer();
#endif
}

void AI_GestureRuntime_ClearChangedFlag(void)
{
    ai_rt_changed_flag = 0U;
}

void AI_GestureRuntime_Task(void)
{
#if (AI_GESTURE_RUNTIME_ENABLE != 0U)
    uint32_t now_tick;
    uint8_t need_finalize;
    uint32_t quiet_ms;

    now_tick = HAL_GetTick();

    if (ai_rt_state == AI_RT_STATE_IDLE)
    {
        if ((mgc_input_active != 0U) && (mgc_ctrl_fresh != 0U))
        {
            AI_RT_BeginSettle(now_tick);
        }
        return;
    }

    if (ai_rt_state == AI_RT_STATE_SETTLE)
    {
        if (mgc_input_active == 0U)
        {
            ai_rt_drop_count++;
            AI_RT_ResetBuffer();
            ai_rt_state = AI_RT_STATE_IDLE;
            return;
        }

        if ((now_tick - rt_enter_tick) >= AI_RT_ENTER_SETTLE_MS)
        {
            if (mgc_ctrl_fresh != 0U)
            {
                AI_RT_StartCapture(now_tick);
                AI_RT_AppendCurrentPoint(now_tick);
            }
        }
        return;
    }

    if (ai_rt_state == AI_RT_STATE_CAPTURING)
    {
        if (mgc_ctrl_fresh != 0U)
        {
            AI_RT_AppendCurrentPoint(now_tick);
        }

        if (rt_has_motion != 0U)
        {
            quiet_ms = now_tick - rt_last_motion_tick;
        }
        else
        {
            quiet_ms = 0U;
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
        else if (mgc_input_lost_ms >= 25U)
        {
            need_finalize = 1U;
        }
        else if ((rt_has_motion != 0U) && (quiet_ms >= AI_RT_QUIET_END_MS))
        {
            need_finalize = 1U;
        }
        else if ((now_tick - rt_start_tick) >= AI_RT_MAX_CAPTURE_MS)
        {
            need_finalize = 1U;
        }
        else
        {
            need_finalize = 0U;
        }

        if (need_finalize != 0U)
        {
            AI_RT_FinalizeCapture();
        }
        return;
    }

    if (ai_rt_state == AI_RT_STATE_WAIT_RELEASE)
    {
        if (mgc_input_active == 0U)
        {
            AI_RT_ResetBuffer();
            ai_rt_state = AI_RT_STATE_IDLE;
        }
        return;
    }

    ai_rt_state = AI_RT_STATE_IDLE;
#endif
}