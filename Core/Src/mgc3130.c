#include "mgc3130.h"
#include "i2c.h"

#define MGC3130_7BIT_ADDR        0x42
#define MGC3130_I2C_ADDR         (MGC3130_7BIT_ADDR << 1)

#define MGC_STATUS_OK            0x00
#define MGC_STATUS_NO_TS         0xFE


/* ===================== Core tuning ===================== */
/* High-sensitivity version for real enclosure test.
   Main changes: lower Z acceptance threshold, shorter stroke settle time,
   smaller stroke delta threshold, and faster filter response. */

#define MGC_INPUT_LOST_MS             35U
#define MGC_INPUT_ENTER_CONFIRM       1U

#define MGC_WORK_DIR_DELTA_TH_X       4800
#define MGC_WORK_DIR_DELTA_TH_Y       5600

#define MGC_WORK_DIR_COOLDOWN_MS      28U

#define MGC_WORK_DOMINANT_RATIO_X     2
#define MGC_WORK_DOMINANT_RATIO_Y     2

#define MGC_WORK_MINOR_AXIS_MAX_X     12000
#define MGC_WORK_MINOR_AXIS_MAX_Y     9000

#define MGC_BLOCK_STABLE_CONFIRM      1U
#define MGC_BLOCK_CHANGE_COOLDOWN_MS  10U

#define MGC_ZERO_REJECT_LIMIT         5U
#define MGC_AXIS_ZERO_LIMIT           200U
#define MGC_AXIS_ZERO_PREV_MIN        3000U

#define MGC_SINGLE_AXIS_JUMP_LIMIT    22000
#define MGC_OTHER_AXIS_STABLE_LIMIT   5000

#define MGC_DIR_THRESHOLD_X           1400
#define MGC_DIR_THRESHOLD_Y           1500
#define MGC_DIR_THRESHOLD_Z           2200
#define MGC_DIR_COOLDOWN_MS           30U

#define MGC_CTRL_X_MIN                3000U
#define MGC_CTRL_X_MAX                62500U
#define MGC_CTRL_Y_MIN                3000U
#define MGC_CTRL_Y_MAX                62500U

#define MGC_CTRL_Z_MIN                900U
#define MGC_CTRL_Z_MAX                64500U

#define MGC_FILTER_DEADBAND           60
#define MGC_FILTER_DIV                1

#define MGC_NOTE_COUNT                12U
#define MGC_NOTE_HYST                 500U

static const uint32_t mgc_note_freq_table[MGC_NOTE_COUNT] =
{
    262, 277, 294, 311, 330, 349,
    370, 392, 415, 440, 466, 494
};


/* ===================== Stroke-level gesture recognizer tuning ===================== */

#define MGC_STROKE_INPUT_LOST_RESET_MS       180U

#define MGC_STROKE_X_SCALE_Q10               1024U
#define MGC_STROKE_Y_SCALE_Q10               1700U

#define MGC_STROKE_MIN_SAMPLE_COUNT          2U
#define MGC_STROKE_MIN_DURATION_MS           8U
#define MGC_STROKE_ENTER_SETTLE_MS           6U
#define MGC_STROKE_ARM_START_DELTA_X         720U
#define MGC_STROKE_ARM_START_DELTA_Y         240U

#define MGC_STROKE_ARM_MOTION_STEP_DELTA     190U
#define MGC_STROKE_MOTION_SETTLE_SAMPLES     1U
#define MGC_STROKE_REACQUIRE_JUMP_DELTA      18000U

#define MGC_STROKE_LOCK_HOLD_MS              90U
#define MGC_STROKE_LOCK_MAX_MS               620U

#define MGC_STROKE_MIN_DELTA_X               2550U
#define MGC_STROKE_MIN_DELTA_Y               1250U
#define MGC_STROKE_REVERSE_MIN_DELTA_X       3400U
#define MGC_STROKE_REVERSE_MIN_DELTA_Y       1600U

#define MGC_STROKE_OPPOSITE_MIN_INTERVAL_MS  70U
#define MGC_STROKE_OPPOSITE_MIN_DELTA_X      2200U
#define MGC_STROKE_OPPOSITE_MIN_DELTA_Y      1550U

#define MGC_STROKE_CONFIDENCE_MIN_PERMIL     610U
#define MGC_STROKE_CONFIDENCE_MIN_PERMIL_X   520U
#define MGC_STROKE_CONFIDENCE_MIN_PERMIL_Y   560U

/*
   No-training AI version:
   lower speed floor slightly, then use multi-feature score to reject false strokes.
*/
#define MGC_STROKE_MIN_SPEED_PER_SEC         60U

#define MGC_STROKE_AXIS_DOMINANT_NUM         26U
#define MGC_STROKE_AXIS_DOMINANT_DEN         10U

#define MGC_STROKE_GLOBAL_MIN_INTERVAL_MS    80U

#define MGC_STROKE_QUIET_STEP_DELTA          360U
#define MGC_STROKE_QUIET_REARM_MS            170U

#define MGC_STROKE_MAX_TRACK_MS              900U


/* ===================== No-training AI fusion classifier ===================== */

/*
   This is not a trained ML model.
   It is a lightweight AI-style multi-feature fusion classifier:
     - displacement score
     - axis confidence score
     - trajectory straightness score
     - speed score

   Output:
     NONE / UP / RIGHT / DOWN / LEFT
*/
#define MGC_AI_MIN_DELTA_FACTOR_NUM          58U
#define MGC_AI_MIN_DELTA_FACTOR_DEN          100U

#define MGC_AI_CONFIDENCE_FLOOR_X            500U
#define MGC_AI_CONFIDENCE_FLOOR_Y            470U

#define MGC_AI_STRAIGHTNESS_FLOOR_X          360U
#define MGC_AI_STRAIGHTNESS_FLOOR_Y          220U

#define MGC_AI_SCORE_MIN_X                   50U
#define MGC_AI_SCORE_MIN_Y                   34U

#define MGC_AI_CONFIDENCE_HIGH               900U
#define MGC_AI_STRAIGHTNESS_HIGH             900U
#define MGC_AI_SPEED_HIGH_PER_SEC            4200U

/* Edge-confirm + strict horizontal-priority version:
   left/right swipes on the real board often carry Y drift.
   Horizontal movement is protected first; vertical is accepted only when
   Y is clearly dominant or the hand really finishes in the vertical edge. */
#define MGC_STROKE_VERTICAL_PRIORITY_NUM     170U
#define MGC_STROKE_VERTICAL_PRIORITY_DEN     100U
#define MGC_STROKE_VERTICAL_FORCE_DELTA       1750U

/* Horizontal rescue/protection:
   Once X displacement is clearly present, keep LEFT/RIGHT unless the scaled Y
   component is much larger than X.  This directly fixes LEFT/RIGHT being stolen
   by UP/DOWN. */
#define MGC_STROKE_HORIZONTAL_RESCUE_DELTA    1350U
#define MGC_STROKE_HORIZONTAL_RESCUE_RATIO    260U

/* Edge-confirm trigger mode:
   A stroke is not fired in the middle of the travel.
   The trajectory classifier still runs, but the note is emitted only after
   the hand reaches the matching border zone.  This prevents a partial swipe
   or Y-drift from stealing LEFT/RIGHT before the hand reaches the side. */
#define MGC_STROKE_EDGE_CONFIRM_ENABLE        1U
#define MGC_STROKE_EDGE_LEFT_MAX              22000U
#define MGC_STROKE_EDGE_RIGHT_MIN             43500U
#define MGC_STROKE_EDGE_DOWN_MAX              22000U
#define MGC_STROKE_EDGE_UP_MIN                43500U
#define MGC_STROKE_EDGE_MIN_DELTA_X           1850U
#define MGC_STROKE_EDGE_MIN_DELTA_Y           1150U
#define MGC_STROKE_EDGE_HORIZONTAL_GUARD_DELTA 1600U
#define MGC_STROKE_EDGE_HORIZONTAL_GUARD_RATIO 135U
#define MGC_STROKE_EDGE_VERTICAL_RATIO         150U

/* Safety fallback:
   Edge confirmation is preferred, but the board may never report coordinates
   deep enough into a border zone.  In that case, after a short travel window,
   fire the stable trajectory direction once instead of becoming silent. */
#define MGC_STROKE_EDGE_FALLBACK_ENABLE       1U
#define MGC_STROKE_EDGE_FALLBACK_MS           135U
#define MGC_STROKE_EDGE_FALLBACK_DELTA_X      3400U
#define MGC_STROKE_EDGE_FALLBACK_DELTA_Y      2100U
#define MGC_STROKE_EDGE_FALLBACK_VERTICAL_RATIO 155U


/* Down stroke is the weakest direction on the actual board/hand posture.
   Give DOWN a separate, mild boost without changing the UP/LEFT/RIGHT mapping. */
#define MGC_STROKE_DOWN_DELTA_NUM            80U
#define MGC_STROKE_DOWN_DELTA_DEN            100U
#define MGC_STROKE_DOWN_DELTA_FLOOR          820U
#define MGC_AI_CONFIDENCE_FLOOR_DOWN         380U
#define MGC_AI_STRAIGHTNESS_FLOOR_DOWN       220U
#define MGC_AI_SCORE_MIN_DOWN                20U

/* Wider velocity range for stronger loud/soft difference. */
#define MGC_STROKE_VELOCITY_MIN              38U
#define MGC_STROKE_VELOCITY_MID              88U
#define MGC_STROKE_VELOCITY_MAX              127U
#define MGC_STROKE_VELOCITY_LOW_SPEED        180U
#define MGC_STROKE_VELOCITY_MID_SPEED        1800U
#define MGC_STROKE_VELOCITY_HIGH_SPEED       4200U


/* ===================== Internal variables ===================== */

static uint8_t  mgc_raw_buf[24];
static uint8_t  mgc_ack_buf[16];

static uint16_t mgc_last_x = 0;
static uint16_t mgc_last_y = 0;
static uint16_t mgc_last_z = 0;

static uint16_t mgc_prev_x = 0;
static uint16_t mgc_prev_y = 0;
static uint16_t mgc_prev_z = 0;

static uint8_t  mgc_have_xyz = 0;

static uint8_t  mgc_input_enter_filter = 0;
static uint32_t mgc_input_last_fresh_tick = 0;

static uint8_t  mgc_block_candidate = 0;
static uint8_t  mgc_block_candidate_count = 0;
static uint32_t mgc_block_last_event_tick = 0;

static MGC3130_Direction_t mgc_last_direction = MGC3130_DIR_NONE;
static uint32_t mgc_last_dir_tick = 0;

static uint16_t mgc_work_anchor_x = 0;
static uint16_t mgc_work_anchor_y = 0;
static uint8_t  mgc_work_anchor_valid = 0;
static uint32_t mgc_work_mode_last_event_tick = 0;


/* ===================== Watch variables ===================== */

volatile uint16_t mgc_raw_x_watch = 0;
volatile uint16_t mgc_raw_y_watch = 0;
volatile uint16_t mgc_raw_z_watch = 0;

volatile uint16_t mgc_ctrl_x = 0;
volatile uint16_t mgc_ctrl_y = 0;
volatile uint16_t mgc_ctrl_z = 0;

volatile uint16_t mgc_ctrl_x_limited = 0;
volatile uint16_t mgc_ctrl_y_limited = 0;
volatile uint16_t mgc_ctrl_z_limited = 0;

volatile uint8_t  mgc_ctrl_valid = 0;
volatile uint8_t  mgc_ctrl_fresh = 0;
volatile uint8_t  mgc_ctrl_in_zone = 0;
volatile uint8_t  mgc_ctrl_hold_flag = 0;

volatile uint8_t  mgc_note_valid = 0;
volatile uint8_t  mgc_note_index = 0;
volatile uint8_t  mgc_note_changed_flag = 0;
volatile uint32_t mgc_note_freq = 262;
volatile uint32_t mgc_note_event_seq = 0;

volatile uint8_t  mgc_input_active = 0;
volatile uint8_t  mgc_input_changed_flag = 0;
volatile uint8_t  mgc_input_event = MGC3130_INPUT_EVENT_NONE;
volatile uint32_t mgc_input_event_seq = 0;
volatile uint32_t mgc_input_enter_count = 0;
volatile uint32_t mgc_input_leave_count = 0;
volatile uint32_t mgc_input_lost_ms = 0;

volatile uint8_t  mgc_block_id = 0;
volatile uint8_t  mgc_block_x_index = 0;
volatile uint8_t  mgc_block_y_index = 0;
volatile uint8_t  mgc_block_candidate_watch = 0;
volatile uint8_t  mgc_block_changed_flag = 0;
volatile uint8_t  mgc_block_from_id = 0;
volatile uint8_t  mgc_block_to_id = 0;
volatile uint8_t  mgc_block_direction = MGC3130_DIR_NONE;
volatile uint32_t mgc_block_event_seq = 0;
volatile uint32_t mgc_block_change_count = 0;

volatile uint8_t  mgc_work_mode = MGC3130_WORK_MODE_NONE;
volatile uint8_t  mgc_work_mode_changed_flag = 0;
volatile uint32_t mgc_work_mode_event_seq = 0;
volatile uint32_t mgc_work_mode_change_count = 0;
volatile int32_t  mgc_work_dx = 0;
volatile int32_t  mgc_work_dy = 0;
volatile uint16_t mgc_work_from_x = 0;
volatile uint16_t mgc_work_from_y = 0;
volatile uint16_t mgc_work_to_x = 0;
volatile uint16_t mgc_work_to_y = 0;

volatile uint8_t  mgc_dbg_head3 = 0;
volatile uint8_t  mgc_dbg_head4 = 0;
volatile uint8_t  mgc_dbg_read_status = 0xFF;

volatile uint32_t mgc_dbg_valid_count = 0;
volatile uint32_t mgc_dbg_status_count = 0;
volatile uint32_t mgc_dbg_no_ts_count = 0;
volatile uint32_t mgc_dbg_other_count = 0;
volatile uint32_t mgc_dbg_zero_reject_count = 0;
volatile uint32_t mgc_dbg_jump_reject_count = 0;
volatile uint32_t mgc_dbg_z_reject_count = 0;

volatile uint8_t  mgc_ts_before_read = 0;
volatile uint8_t  mgc_ts_after_read = 0;
volatile uint8_t  mgc_ts_after_force_high = 0;
volatile uint32_t mgc_ts_low_count = 0;
volatile uint32_t mgc_ts_high_count = 0;

volatile uint8_t  mgc_cfg_enable_output_status = 0xFF;
volatile uint8_t  mgc_cfg_lock_output_status = 0xFF;
volatile uint8_t  mgc_cfg_enable_gesture_status = 0xFF;

volatile uint8_t  mgc_ack_read_status = 0xFF;
volatile uint8_t  mgc_ack_type = 0x00;
volatile uint16_t mgc_ack_error_code = 0xFFFF;


/* ===================== Stroke-level gesture watch variables ===================== */

volatile uint8_t  mgc_stroke_state = MGC_STROKE_STATE_IDLE;

volatile uint16_t mgc_stroke_start_x = 0;
volatile uint16_t mgc_stroke_start_y = 0;
volatile uint16_t mgc_stroke_current_x = 0;
volatile uint16_t mgc_stroke_current_y = 0;

volatile uint32_t mgc_stroke_start_x_norm = 0;
volatile uint32_t mgc_stroke_start_y_norm = 0;
volatile uint32_t mgc_stroke_current_x_norm = 0;
volatile uint32_t mgc_stroke_current_y_norm = 0;

static uint16_t mgc_stroke_last_x = 0;
static uint16_t mgc_stroke_last_y = 0;
static uint32_t mgc_stroke_last_x_norm = 0;
static uint32_t mgc_stroke_last_y_norm = 0;
static uint16_t mgc_stroke_fire_x = 0;
static uint16_t mgc_stroke_fire_y = 0;
static uint32_t mgc_stroke_fire_x_norm = 0;
static uint32_t mgc_stroke_fire_y_norm = 0;

volatile int32_t  mgc_stroke_dx = 0;
volatile int32_t  mgc_stroke_dy = 0;

volatile uint32_t mgc_stroke_abs_dx = 0;
volatile uint32_t mgc_stroke_abs_dy = 0;
volatile uint32_t mgc_stroke_major_delta = 0;
volatile uint32_t mgc_stroke_minor_delta = 0;
volatile uint32_t mgc_stroke_speed_per_sec = 0;

volatile uint16_t mgc_stroke_confidence_permil = 0;

volatile uint8_t  mgc_stroke_candidate_dir = MGC3130_WORK_MODE_NONE;
volatile uint8_t  mgc_stroke_last_dir = MGC3130_WORK_MODE_NONE;
volatile uint8_t  mgc_stroke_note = 0;
volatile uint8_t  mgc_stroke_velocity = 0;
volatile uint8_t  mgc_stroke_changed_flag = 0;

volatile uint32_t mgc_stroke_event_seq = 0;
volatile uint32_t mgc_stroke_fire_count = 0;
volatile uint32_t mgc_stroke_rearm_count = 0;
volatile uint32_t mgc_stroke_reset_count = 0;
volatile uint32_t mgc_stroke_low_confidence_count = 0;
volatile uint32_t mgc_stroke_low_speed_count = 0;
volatile uint32_t mgc_stroke_same_continue_suppress_count = 0;
volatile uint32_t mgc_stroke_interval_suppress_count = 0;
volatile uint32_t mgc_stroke_axis_reject_count = 0;
volatile uint32_t mgc_stroke_enter_wait_ms = 0;
volatile uint32_t mgc_stroke_min_duration_reject_count = 0;
volatile uint32_t mgc_stroke_arm_start_reject_count = 0;
volatile uint32_t mgc_stroke_lock_hold_wait_count = 0;
volatile uint32_t mgc_stroke_motion_settle_sample = 0;
volatile uint32_t mgc_stroke_motion_settle_count = 0;
volatile uint32_t mgc_stroke_reacquire_jump_count = 0;
volatile uint32_t mgc_stroke_opposite_fire_count = 0;
volatile uint32_t mgc_stroke_opposite_reject_count = 0;

volatile uint8_t  mgc_stroke_edge_zone = MGC3130_WORK_MODE_NONE;
volatile uint8_t  mgc_stroke_edge_candidate_dir = MGC3130_WORK_MODE_NONE;
volatile uint8_t  mgc_stroke_edge_fire_dir = MGC3130_WORK_MODE_NONE;
volatile uint32_t mgc_stroke_edge_wait_count = 0;
volatile uint32_t mgc_stroke_edge_fire_count = 0;
volatile uint32_t mgc_stroke_edge_reject_count = 0;
volatile uint32_t mgc_stroke_edge_fallback_fire_count = 0;


/* ===================== No-training AI watch variables ===================== */

volatile uint8_t  mgc_ai_candidate_dir = MGC3130_WORK_MODE_NONE;
volatile uint8_t  mgc_ai_result_dir = MGC3130_WORK_MODE_NONE;
volatile uint16_t mgc_ai_score = 0;
volatile uint16_t mgc_ai_confidence_permil = 0;
volatile uint16_t mgc_ai_straightness_permil = 0;
volatile uint32_t mgc_ai_path_length = 0;
volatile uint32_t mgc_ai_speed_per_sec = 0;
volatile uint32_t mgc_ai_accept_count = 0;
volatile uint32_t mgc_ai_reject_score_count = 0;
volatile uint32_t mgc_ai_reject_straight_count = 0;
volatile uint32_t mgc_ai_reject_delta_count = 0;


static uint32_t mgc_stroke_enter_start_tick = 0;

static uint32_t mgc_stroke_start_tick = 0;
static uint32_t mgc_stroke_last_update_tick = 0;
static uint32_t mgc_stroke_last_fire_tick = 0;
static uint32_t mgc_stroke_quiet_ms = 0;
static uint32_t mgc_stroke_sample_count = 0;
static uint32_t mgc_stroke_path_length = 0;
static uint8_t  mgc_stroke_session_fired = 0;


/* ===================== Private prototypes ===================== */

static int32_t MGC_Abs32(int32_t value);
static uint16_t MGC_ClampU16(uint16_t value, uint16_t min_value, uint16_t max_value);
static uint16_t MGC_LightFilterU16(uint16_t old_value, uint16_t new_value);
static uint16_t MGC_AI_ScoreRangeU16(uint32_t value, uint32_t low, uint32_t high, uint16_t max_score);

static void MGC_TS_Input(void);
static void MGC_TS_OutputPP(void);
static void MGC3130_Reset(void);
static uint8_t MGC3130_CheckAddress(void);

static uint8_t MGC3130_ReadBlock(uint8_t *buf, uint16_t len, uint32_t timeout);
static uint8_t MGC3130_WriteRuntimeParameter(const uint8_t *param12);
static uint8_t MGC3130_EnableDataOutput(void);
static uint8_t MGC3130_LockDataOutput(void);
static uint8_t MGC3130_EnableGestures(void);
static void MGC3130_Configure(void);

static uint8_t MGC3130_ReadOnceRaw(uint16_t *x, uint16_t *y, uint16_t *z);
static uint8_t MGC3130_AcceptCoordinate(uint16_t raw_x, uint16_t raw_y, uint16_t raw_z);

static void MGC3130_UpdateControlLayer(void);
static void MGC3130_UpdateInputState(uint8_t fresh);
static void MGC3130_UpdateNoteByX(void);
static void MGC3130_UpdateBlockByXY(void);
static void MGC3130_UpdateWorkModeByCumulativeDelta(uint16_t new_x, uint16_t new_y);
static MGC3130_Direction_t MGC3130_UpdateDirection(uint16_t old_x, uint16_t old_y, uint16_t old_z, uint16_t new_x, uint16_t new_y, uint16_t new_z);

static uint8_t MGC3130_XToNoteIndex(uint16_t x);
static uint8_t MGC3130_XToBlockColumn(uint16_t x);
static uint8_t MGC3130_YToBlockRow(uint16_t y);
static uint8_t MGC3130_BlockIdFromXY(uint16_t x, uint16_t y);
static MGC3130_Direction_t MGC3130_DirectionFromBlock(uint8_t old_block, uint8_t new_block);
static uint8_t MGC3130_WorkModeFromDelta4(int32_t dx, int32_t dy);

static void MGC3130_StrokeInit(void);
static uint8_t MGC3130_StrokeInputGone(void);
static uint32_t MGC3130_StrokeScaleX(uint16_t x);
static uint32_t MGC3130_StrokeScaleY(uint16_t y);
static uint8_t MGC3130_StrokeDirInEdge(uint8_t dir, uint16_t x, uint16_t y);
static uint8_t MGC3130_StrokeGetEdgeZone(uint16_t x, uint16_t y, uint8_t preferred_dir);
static uint8_t MGC3130_StrokeGetEdgeConfirmedDir(uint8_t ai_dir);
static uint8_t MGC3130_StrokeGetFallbackDir(uint8_t ai_dir, uint32_t duration_ms);
static uint32_t MGC3130_StrokeMajorForDir(uint8_t dir, uint32_t abs_dx, uint32_t abs_dy);
static void MGC3130_StrokeArm(uint16_t x, uint16_t y, uint32_t now_tick);
static void MGC3130_StrokeStartMotionSettle(uint32_t now_tick);
static void MGC3130_StrokeStartTracking(uint16_t x, uint16_t y, uint32_t now_tick);
static uint8_t MGC3130_StrokeGetDirection(int32_t dx,
                                          int32_t dy,
                                          uint32_t min_delta_x,
                                          uint32_t min_delta_y,
                                          uint32_t duration_ms,
                                          uint32_t path_length,
                                          uint16_t *confidence_out,
                                          uint32_t *major_out,
                                          uint32_t *minor_out);

static uint8_t MGC3130_StrokeGetNoteFromDir(uint8_t dir);
static uint8_t MGC3130_StrokeGetVelocityFromSpeed(uint32_t speed_per_sec);
static void MGC3130_StrokeFire(uint8_t dir, uint32_t speed_per_sec, uint32_t now_tick);


/* ===================== Utility ===================== */

static int32_t MGC_Abs32(int32_t value)
{
    return (value < 0) ? -value : value;
}

static uint16_t MGC_ClampU16(uint16_t value, uint16_t min_value, uint16_t max_value)
{
    if (value < min_value)
    {
        return min_value;
    }

    if (value > max_value)
    {
        return max_value;
    }

    return value;
}

static uint16_t MGC_LightFilterU16(uint16_t old_value, uint16_t new_value)
{
    int32_t diff;

    diff = (int32_t)new_value - (int32_t)old_value;

    if (MGC_Abs32(diff) <= MGC_FILTER_DEADBAND)
    {
        return old_value;
    }

    return (uint16_t)((int32_t)old_value + diff / MGC_FILTER_DIV);
}

static uint16_t MGC_AI_ScoreRangeU16(uint32_t value, uint32_t low, uint32_t high, uint16_t max_score)
{
    uint32_t score;

    if (high <= low)
    {
        return 0;
    }

    if (value <= low)
    {
        return 0;
    }

    if (value >= high)
    {
        return max_score;
    }

    score = ((value - low) * (uint32_t)max_score) / (high - low);

    if (score > max_score)
    {
        score = max_score;
    }

    return (uint16_t)score;
}


/* ===================== GPIO / reset / address ===================== */

static void MGC_TS_Input(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    GPIO_InitStruct.Pin = MGC_TS_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;

    HAL_GPIO_Init(MGC_TS_GPIO_Port, &GPIO_InitStruct);
}

static void MGC_TS_OutputPP(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    GPIO_InitStruct.Pin = MGC_TS_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;

    HAL_GPIO_Init(MGC_TS_GPIO_Port, &GPIO_InitStruct);
}

static void MGC3130_Reset(void)
{
    HAL_GPIO_WritePin(MGC_MCLR_GPIO_Port, MGC_MCLR_Pin, GPIO_PIN_RESET);
    HAL_Delay(500);

    HAL_GPIO_WritePin(MGC_MCLR_GPIO_Port, MGC_MCLR_Pin, GPIO_PIN_SET);
    HAL_Delay(3000);
}

static uint8_t MGC3130_CheckAddress(void)
{
    HAL_StatusTypeDef ret;

    ret = HAL_I2C_IsDeviceReady(
        &hi2c1,
        (uint16_t)MGC3130_I2C_ADDR,
        3,
        100
    );

    return (ret == HAL_OK) ? MGC3130_OK : MGC3130_ERROR;
}


/* ===================== Low-level I2C ===================== */

static uint8_t MGC3130_ReadBlock(uint8_t *buf, uint16_t len, uint32_t timeout)
{
    HAL_StatusTypeDef ret;

    MGC_TS_Input();
    HAL_Delay(1);

    mgc_ts_before_read = (uint8_t)HAL_GPIO_ReadPin(MGC_TS_GPIO_Port, MGC_TS_Pin);

    if (mgc_ts_before_read == GPIO_PIN_SET)
    {
        mgc_ts_high_count++;
        return MGC_STATUS_NO_TS;
    }

    mgc_ts_low_count++;

    MGC_TS_OutputPP();
    HAL_GPIO_WritePin(MGC_TS_GPIO_Port, MGC_TS_Pin, GPIO_PIN_RESET);
    HAL_Delay(1);

    ret = HAL_I2C_Mem_Read(
        &hi2c1,
        (uint16_t)MGC3130_I2C_ADDR,
        0x00,
        I2C_MEMADD_SIZE_8BIT,
        buf,
        len,
        timeout
    );

    HAL_GPIO_WritePin(MGC_TS_GPIO_Port, MGC_TS_Pin, GPIO_PIN_SET);
    HAL_Delay(1);

    mgc_ts_after_force_high = (uint8_t)HAL_GPIO_ReadPin(MGC_TS_GPIO_Port, MGC_TS_Pin);

    MGC_TS_Input();
    HAL_Delay(1);

    mgc_ts_after_read = (uint8_t)HAL_GPIO_ReadPin(MGC_TS_GPIO_Port, MGC_TS_Pin);

    return (ret == HAL_OK) ? MGC_STATUS_OK : MGC3130_ERROR;
}

static uint8_t MGC3130_WriteRuntimeParameter(const uint8_t *param12)
{
    uint8_t tx_buf[16];
    HAL_StatusTypeDef ret;
    uint8_t i;

    tx_buf[0] = 0x10;
    tx_buf[1] = 0x00;
    tx_buf[2] = 0x00;
    tx_buf[3] = 0xA2;

    for (i = 0; i < 12; i++)
    {
        tx_buf[4 + i] = param12[i];
    }

    for (i = 0; i < 16; i++)
    {
        mgc_ack_buf[i] = 0xEE;
    }

    mgc_ack_read_status = 0xFF;
    mgc_ack_type = 0x00;
    mgc_ack_error_code = 0xFFFF;

    ret = HAL_I2C_Master_Transmit(
        &hi2c1,
        (uint16_t)MGC3130_I2C_ADDR,
        tx_buf,
        16,
        300
    );

    return (ret == HAL_OK) ? 0 : 1;
}

static uint8_t MGC3130_EnableDataOutput(void)
{
    const uint8_t param[12] =
    {
        0xA0, 0x00, 0x00, 0x00,
        0x1E, 0x00, 0x00, 0x00,
        0xFF, 0xFF, 0xFF, 0xFF
    };

    return MGC3130_WriteRuntimeParameter(param);
}

static uint8_t MGC3130_LockDataOutput(void)
{
    const uint8_t param[12] =
    {
        0xA1, 0x00, 0x00, 0x00,
        0x1E, 0x00, 0x00, 0x00,
        0xFF, 0xFF, 0xFF, 0xFF
    };

    return MGC3130_WriteRuntimeParameter(param);
}

static uint8_t MGC3130_EnableGestures(void)
{
    const uint8_t param[12] =
    {
        0x85, 0x00, 0x00, 0x00,
        0x7F, 0x00, 0x00, 0x00,
        0x7F, 0x00, 0x00, 0x00
    };

    return MGC3130_WriteRuntimeParameter(param);
}

static void MGC3130_Configure(void)
{
    mgc_cfg_enable_output_status = MGC3130_EnableDataOutput();
    HAL_Delay(50);

    mgc_cfg_lock_output_status = MGC3130_LockDataOutput();
    HAL_Delay(50);

    mgc_cfg_enable_gesture_status = MGC3130_EnableGestures();
    HAL_Delay(50);
}


/* ===================== Init ===================== */

uint8_t MGC3130_Init(void)
{
    mgc_have_xyz = 0;

    mgc_last_x = 0;
    mgc_last_y = 0;
    mgc_last_z = 0;

    mgc_prev_x = 0;
    mgc_prev_y = 0;
    mgc_prev_z = 0;

    mgc_input_enter_filter = 0;
    mgc_input_last_fresh_tick = 0;

    mgc_block_candidate = 0;
    mgc_block_candidate_count = 0;
    mgc_block_last_event_tick = 0;

    mgc_last_direction = MGC3130_DIR_NONE;
    mgc_last_dir_tick = 0;

    mgc_work_anchor_x = 0;
    mgc_work_anchor_y = 0;
    mgc_work_anchor_valid = 0;
    mgc_work_mode_last_event_tick = 0;

    mgc_raw_x_watch = 0;
    mgc_raw_y_watch = 0;
    mgc_raw_z_watch = 0;

    mgc_ctrl_x = 0;
    mgc_ctrl_y = 0;
    mgc_ctrl_z = 0;

    mgc_ctrl_x_limited = 0;
    mgc_ctrl_y_limited = 0;
    mgc_ctrl_z_limited = 0;

    mgc_ctrl_valid = 0;
    mgc_ctrl_fresh = 0;
    mgc_ctrl_in_zone = 0;
    mgc_ctrl_hold_flag = 0;

    mgc_note_valid = 0;
    mgc_note_index = 0;
    mgc_note_changed_flag = 0;
    mgc_note_freq = mgc_note_freq_table[0];
    mgc_note_event_seq = 0;

    mgc_input_active = 0;
    mgc_input_changed_flag = 0;
    mgc_input_event = MGC3130_INPUT_EVENT_NONE;
    mgc_input_event_seq = 0;
    mgc_input_enter_count = 0;
    mgc_input_leave_count = 0;
    mgc_input_lost_ms = 0;

    mgc_block_id = 0;
    mgc_block_x_index = 0;
    mgc_block_y_index = 0;
    mgc_block_candidate_watch = 0;
    mgc_block_changed_flag = 0;
    mgc_block_from_id = 0;
    mgc_block_to_id = 0;
    mgc_block_direction = MGC3130_DIR_NONE;
    mgc_block_event_seq = 0;
    mgc_block_change_count = 0;

    mgc_work_mode = MGC3130_WORK_MODE_NONE;
    mgc_work_mode_changed_flag = 0;
    mgc_work_mode_event_seq = 0;
    mgc_work_mode_change_count = 0;
    mgc_work_dx = 0;
    mgc_work_dy = 0;
    mgc_work_from_x = 0;
    mgc_work_from_y = 0;
    mgc_work_to_x = 0;
    mgc_work_to_y = 0;

    mgc_dbg_head3 = 0;
    mgc_dbg_head4 = 0;
    mgc_dbg_read_status = 0xFF;

    mgc_dbg_valid_count = 0;
    mgc_dbg_status_count = 0;
    mgc_dbg_no_ts_count = 0;
    mgc_dbg_other_count = 0;
    mgc_dbg_zero_reject_count = 0;
    mgc_dbg_jump_reject_count = 0;
    mgc_dbg_z_reject_count = 0;

    mgc_ts_before_read = 0;
    mgc_ts_after_read = 0;
    mgc_ts_after_force_high = 0;
    mgc_ts_low_count = 0;
    mgc_ts_high_count = 0;

    mgc_ai_candidate_dir = MGC3130_WORK_MODE_NONE;
    mgc_ai_result_dir = MGC3130_WORK_MODE_NONE;
    mgc_ai_score = 0;
    mgc_ai_confidence_permil = 0;
    mgc_ai_straightness_permil = 0;
    mgc_ai_path_length = 0;
    mgc_ai_speed_per_sec = 0;
    mgc_ai_accept_count = 0;
    mgc_ai_reject_score_count = 0;
    mgc_ai_reject_straight_count = 0;
    mgc_ai_reject_delta_count = 0;

    MGC3130_StrokeInit();

    MGC3130_Reset();

    if (MGC3130_CheckAddress() != MGC3130_OK)
    {
        return MGC3130_ERROR;
    }

    MGC3130_Configure();

    return MGC3130_OK;
}


/* ===================== Raw read ===================== */

static uint8_t MGC3130_ReadOnceRaw(uint16_t *x, uint16_t *y, uint16_t *z)
{
    uint8_t status;
    uint8_t i;

    for (i = 0; i < 24; i++)
    {
        mgc_raw_buf[i] = 0xEE;
    }

    status = MGC3130_ReadBlock(mgc_raw_buf, 24, 100);
    mgc_dbg_read_status = status;

    if (status == MGC_STATUS_NO_TS)
    {
        mgc_dbg_no_ts_count++;
        return MGC3130_NO_DATA;
    }

    if (status != MGC_STATUS_OK)
    {
        return MGC3130_ERROR;
    }

    mgc_dbg_head3 = mgc_raw_buf[3];
    mgc_dbg_head4 = mgc_raw_buf[4];

    if (mgc_raw_buf[4] == 0x1F)
    {
        mgc_dbg_status_count++;
        MGC3130_Configure();
        return MGC3130_NO_DATA;
    }

    if ((mgc_raw_buf[3] == 0x91) && (mgc_raw_buf[4] == 0x1E))
    {
        if ((mgc_raw_buf[7] & 0x01) == 0)
        {
            mgc_dbg_other_count++;
            return MGC3130_NO_DATA;
        }

        *x = ((uint16_t)mgc_raw_buf[18]) | ((uint16_t)mgc_raw_buf[19] << 8);
        *y = ((uint16_t)mgc_raw_buf[20]) | ((uint16_t)mgc_raw_buf[21] << 8);
        *z = ((uint16_t)mgc_raw_buf[22]) | ((uint16_t)mgc_raw_buf[23] << 8);

        return MGC3130_OK;
    }

    mgc_dbg_other_count++;
    return MGC3130_NO_DATA;
}


/* ===================== Coordinate accept / hold ===================== */

static uint8_t MGC3130_AcceptCoordinate(uint16_t raw_x, uint16_t raw_y, uint16_t raw_z)
{
    int32_t dx;
    int32_t dy;
    int32_t dz;
    uint16_t old_x;
    uint16_t old_y;
    uint16_t old_z;
    uint16_t new_x;
    uint16_t new_y;
    uint16_t new_z;

    mgc_raw_x_watch = raw_x;
    mgc_raw_y_watch = raw_y;
    mgc_raw_z_watch = raw_z;

    mgc_ctrl_fresh = 0;

    if ((raw_x <= MGC_ZERO_REJECT_LIMIT) &&
        (raw_y <= MGC_ZERO_REJECT_LIMIT) &&
        (raw_z <= MGC_ZERO_REJECT_LIMIT))
    {
        mgc_dbg_zero_reject_count++;
        return MGC3130_NO_DATA;
    }

    if ((raw_z < MGC_CTRL_Z_MIN) || (raw_z > MGC_CTRL_Z_MAX))
    {
        mgc_dbg_z_reject_count++;
        return MGC3130_NO_DATA;
    }

    if (mgc_have_xyz != 0)
    {
        if ((raw_x <= MGC_AXIS_ZERO_LIMIT) && (mgc_last_x >= MGC_AXIS_ZERO_PREV_MIN))
        {
            mgc_dbg_jump_reject_count++;
            return MGC3130_NO_DATA;
        }

        if ((raw_y <= MGC_AXIS_ZERO_LIMIT) && (mgc_last_y >= MGC_AXIS_ZERO_PREV_MIN))
        {
            mgc_dbg_jump_reject_count++;
            return MGC3130_NO_DATA;
        }

        if ((raw_z <= MGC_AXIS_ZERO_LIMIT) && (mgc_last_z >= MGC_AXIS_ZERO_PREV_MIN))
        {
            mgc_dbg_jump_reject_count++;
            return MGC3130_NO_DATA;
        }

        dx = (int32_t)raw_x - (int32_t)mgc_last_x;
        dy = (int32_t)raw_y - (int32_t)mgc_last_y;
        dz = (int32_t)raw_z - (int32_t)mgc_last_z;

        if ((MGC_Abs32(dx) > MGC_SINGLE_AXIS_JUMP_LIMIT) &&
            (MGC_Abs32(dy) < MGC_OTHER_AXIS_STABLE_LIMIT) &&
            (MGC_Abs32(dz) < MGC_OTHER_AXIS_STABLE_LIMIT))
        {
            mgc_dbg_jump_reject_count++;
            return MGC3130_NO_DATA;
        }

        if ((MGC_Abs32(dy) > MGC_SINGLE_AXIS_JUMP_LIMIT) &&
            (MGC_Abs32(dx) < MGC_OTHER_AXIS_STABLE_LIMIT) &&
            (MGC_Abs32(dz) < MGC_OTHER_AXIS_STABLE_LIMIT))
        {
            mgc_dbg_jump_reject_count++;
            return MGC3130_NO_DATA;
        }
    }

    old_x = mgc_last_x;
    old_y = mgc_last_y;
    old_z = mgc_last_z;

    if (mgc_have_xyz == 0)
    {
        new_x = raw_x;
        new_y = raw_y;
        new_z = raw_z;
    }
    else
    {
        new_x = MGC_LightFilterU16(mgc_last_x, raw_x);
        new_y = MGC_LightFilterU16(mgc_last_y, raw_y);
        new_z = MGC_LightFilterU16(mgc_last_z, raw_z);
    }

    mgc_prev_x = old_x;
    mgc_prev_y = old_y;
    mgc_prev_z = old_z;

    mgc_last_x = new_x;
    mgc_last_y = new_y;
    mgc_last_z = new_z;

    mgc_have_xyz = 1;
    mgc_ctrl_fresh = 1;
    mgc_ctrl_hold_flag = 0;
    mgc_dbg_valid_count++;

    MGC3130_UpdateControlLayer();
    mgc_last_direction = MGC3130_UpdateDirection(old_x, old_y, old_z, new_x, new_y, new_z);

    MGC3130_UpdateWorkModeByCumulativeDelta(new_x, new_y);
    MGC3130_UpdateBlockByXY();
    MGC3130_UpdateNoteByX();

    return MGC3130_OK;
}

static void MGC3130_UpdateControlLayer(void)
{
    mgc_ctrl_x = mgc_last_x;
    mgc_ctrl_y = mgc_last_y;
    mgc_ctrl_z = mgc_last_z;

    mgc_ctrl_x_limited = MGC_ClampU16(mgc_ctrl_x, MGC_CTRL_X_MIN, MGC_CTRL_X_MAX);
    mgc_ctrl_y_limited = MGC_ClampU16(mgc_ctrl_y, MGC_CTRL_Y_MIN, MGC_CTRL_Y_MAX);
    mgc_ctrl_z_limited = MGC_ClampU16(mgc_ctrl_z, MGC_CTRL_Z_MIN, MGC_CTRL_Z_MAX);

    mgc_ctrl_valid = mgc_have_xyz;
    mgc_ctrl_in_zone = 1;
}


/* ===================== Input state ===================== */

static void MGC3130_UpdateInputState(uint8_t fresh)
{
    uint32_t now;

    now = HAL_GetTick();

    if (fresh != 0)
    {
        mgc_input_last_fresh_tick = now;
        mgc_input_lost_ms = 0;

        if (mgc_input_active == 0)
        {
            if (mgc_input_enter_filter < MGC_INPUT_ENTER_CONFIRM)
            {
                mgc_input_enter_filter++;
            }

            if (mgc_input_enter_filter >= MGC_INPUT_ENTER_CONFIRM)
            {
                mgc_input_active = 1;
                mgc_input_event = MGC3130_INPUT_EVENT_ENTER;
                mgc_input_changed_flag = 1;
                mgc_input_event_seq++;
                mgc_input_enter_count++;

                mgc_work_anchor_x = mgc_last_x;
                mgc_work_anchor_y = mgc_last_y;
                mgc_work_anchor_valid = 1;
            }
        }
        else
        {
            mgc_input_event = MGC3130_INPUT_EVENT_NONE;
        }
    }
    else
    {
        mgc_input_enter_filter = 0;

        if (mgc_input_active != 0)
        {
            mgc_input_lost_ms = now - mgc_input_last_fresh_tick;

            if (mgc_input_lost_ms >= MGC_INPUT_LOST_MS)
            {
                mgc_input_active = 0;
                mgc_input_event = MGC3130_INPUT_EVENT_LEAVE;
                mgc_input_changed_flag = 1;
                mgc_input_event_seq++;
                mgc_input_leave_count++;

                mgc_ctrl_hold_flag = 1;
            }
        }
    }
}


/* ===================== Note mapping ===================== */

static uint8_t MGC3130_XToNoteIndex(uint16_t x)
{
    uint32_t span;
    uint32_t pos;
    uint32_t index;

    if (x <= MGC_CTRL_X_MIN)
    {
        return 0;
    }

    if (x >= MGC_CTRL_X_MAX)
    {
        return (uint8_t)(MGC_NOTE_COUNT - 1);
    }

    span = (uint32_t)(MGC_CTRL_X_MAX - MGC_CTRL_X_MIN + 1U);
    pos = (uint32_t)(x - MGC_CTRL_X_MIN);

    index = (pos * MGC_NOTE_COUNT) / span;

    if (index >= MGC_NOTE_COUNT)
    {
        index = MGC_NOTE_COUNT - 1U;
    }

    return (uint8_t)index;
}

static void MGC3130_UpdateNoteByX(void)
{
    uint8_t new_index;

    if (mgc_have_xyz == 0)
    {
        return;
    }

    new_index = MGC3130_XToNoteIndex(mgc_ctrl_x_limited);

    if ((mgc_note_valid == 0) || (new_index != mgc_note_index))
    {
        mgc_note_valid = 1;
        mgc_note_index = new_index;
        mgc_note_freq = mgc_note_freq_table[new_index];
        mgc_note_changed_flag = 1;
        mgc_note_event_seq++;
    }
}


/* ===================== 9-block mapping ===================== */

static uint8_t MGC3130_XToBlockColumn(uint16_t x)
{
    uint32_t span;
    uint32_t pos;
    uint32_t col;

    x = MGC_ClampU16(x, MGC_CTRL_X_MIN, MGC_CTRL_X_MAX);

    span = (uint32_t)(MGC_CTRL_X_MAX - MGC_CTRL_X_MIN + 1U);
    pos = (uint32_t)(x - MGC_CTRL_X_MIN);

    col = (pos * 3U) / span;

    if (col > 2U)
    {
        col = 2U;
    }

    return (uint8_t)col;
}

static uint8_t MGC3130_YToBlockRow(uint16_t y)
{
    uint32_t span;
    uint32_t pos;
    uint32_t row_from_bottom;
    uint32_t row;

    y = MGC_ClampU16(y, MGC_CTRL_Y_MIN, MGC_CTRL_Y_MAX);

    span = (uint32_t)(MGC_CTRL_Y_MAX - MGC_CTRL_Y_MIN + 1U);
    pos = (uint32_t)(y - MGC_CTRL_Y_MIN);

    row_from_bottom = (pos * 3U) / span;

    if (row_from_bottom > 2U)
    {
        row_from_bottom = 2U;
    }

    row = 2U - row_from_bottom;

    return (uint8_t)row;
}

static uint8_t MGC3130_BlockIdFromXY(uint16_t x, uint16_t y)
{
    uint8_t col;
    uint8_t row;

    col = MGC3130_XToBlockColumn(x);
    row = MGC3130_YToBlockRow(y);

    mgc_block_x_index = col;
    mgc_block_y_index = row;

    return (uint8_t)(row * 3U + col + 1U);
}

static MGC3130_Direction_t MGC3130_DirectionFromBlock(uint8_t old_block, uint8_t new_block)
{
    int8_t old_col;
    int8_t old_row;
    int8_t new_col;
    int8_t new_row;
    int8_t dx;
    int8_t dy;

    if ((old_block < 1U) || (old_block > 9U) ||
        (new_block < 1U) || (new_block > 9U))
    {
        return MGC3130_DIR_NONE;
    }

    old_block--;
    new_block--;

    old_col = (int8_t)(old_block % 3U);
    old_row = (int8_t)(old_block / 3U);

    new_col = (int8_t)(new_block % 3U);
    new_row = (int8_t)(new_block / 3U);

    dx = new_col - old_col;
    dy = new_row - old_row;

    if ((dx == 0) && (dy == 0))
    {
        return MGC3130_DIR_NONE;
    }

    if (MGC_Abs32(dx) >= MGC_Abs32(dy))
    {
        return (dx > 0) ? MGC3130_DIR_RIGHT : MGC3130_DIR_LEFT;
    }

    return (dy < 0) ? MGC3130_DIR_UP : MGC3130_DIR_DOWN;
}

static void MGC3130_UpdateBlockByXY(void)
{
    uint8_t new_block;
    uint32_t now;

    now = HAL_GetTick();

    new_block = MGC3130_BlockIdFromXY(mgc_ctrl_x_limited, mgc_ctrl_y_limited);
    mgc_block_candidate_watch = new_block;

    if (new_block == mgc_block_candidate)
    {
        if (mgc_block_candidate_count < MGC_BLOCK_STABLE_CONFIRM)
        {
            mgc_block_candidate_count++;
        }
    }
    else
    {
        mgc_block_candidate = new_block;
        mgc_block_candidate_count = 1;
    }

    if (mgc_block_candidate_count < MGC_BLOCK_STABLE_CONFIRM)
    {
        return;
    }

    if (new_block == mgc_block_id)
    {
        return;
    }

    if ((now - mgc_block_last_event_tick) < MGC_BLOCK_CHANGE_COOLDOWN_MS)
    {
        return;
    }

    mgc_block_from_id = mgc_block_id;
    mgc_block_to_id = new_block;
    mgc_block_direction = MGC3130_DirectionFromBlock(mgc_block_id, new_block);

    mgc_block_id = new_block;
    mgc_block_changed_flag = 1;
    mgc_block_event_seq++;
    mgc_block_change_count++;
    mgc_block_last_event_tick = now;
}


/* ===================== 4-direction work mode ===================== */

static uint8_t MGC3130_WorkModeFromDelta4(int32_t dx, int32_t dy)
{
    int32_t ax;
    int32_t ay;

    ax = MGC_Abs32(dx);
    ay = MGC_Abs32(dy);

    if ((ax >= MGC_WORK_DIR_DELTA_TH_X) &&
        (ax >= ay * MGC_WORK_DOMINANT_RATIO_X) &&
        (ay <= MGC_WORK_MINOR_AXIS_MAX_X))
    {
        if (dx > 0)
        {
            return MGC3130_WORK_MODE_RIGHT;
        }
        else
        {
            return MGC3130_WORK_MODE_LEFT;
        }
    }

    if ((ay >= MGC_WORK_DIR_DELTA_TH_Y) &&
        (ay >= ax * MGC_WORK_DOMINANT_RATIO_Y) &&
        (ax <= MGC_WORK_MINOR_AXIS_MAX_Y))
    {
        if (dy > 0)
        {
            return MGC3130_WORK_MODE_UP;
        }
        else
        {
            return MGC3130_WORK_MODE_DOWN;
        }
    }

    return MGC3130_WORK_MODE_NONE;
}

static void MGC3130_UpdateWorkModeByCumulativeDelta(uint16_t new_x, uint16_t new_y)
{
    uint32_t now;
    int32_t dx;
    int32_t dy;
    uint8_t mode;

    now = HAL_GetTick();

    if (mgc_work_anchor_valid == 0)
    {
        mgc_work_anchor_x = new_x;
        mgc_work_anchor_y = new_y;
        mgc_work_anchor_valid = 1;
        return;
    }

    if ((now - mgc_work_mode_last_event_tick) < MGC_WORK_DIR_COOLDOWN_MS)
    {
        return;
    }

    dx = (int32_t)new_x - (int32_t)mgc_work_anchor_x;
    dy = (int32_t)new_y - (int32_t)mgc_work_anchor_y;

    mgc_work_dx = dx;
    mgc_work_dy = dy;

    mode = MGC3130_WorkModeFromDelta4(dx, dy);

    if (mode != MGC3130_WORK_MODE_NONE)
    {
        mgc_work_from_x = mgc_work_anchor_x;
        mgc_work_from_y = mgc_work_anchor_y;
        mgc_work_to_x = new_x;
        mgc_work_to_y = new_y;

        mgc_work_mode = mode;
        mgc_work_mode_changed_flag = 1;
        mgc_work_mode_event_seq++;
        mgc_work_mode_change_count++;
        mgc_work_mode_last_event_tick = now;

        mgc_work_anchor_x = new_x;
        mgc_work_anchor_y = new_y;
    }
    else
    {
        if ((MGC_Abs32(dx) > 20000) || (MGC_Abs32(dy) > 20000))
        {
            mgc_work_anchor_x = new_x;
            mgc_work_anchor_y = new_y;
        }
    }
}


/* ===================== Stroke-level gesture recognizer ===================== */

static void MGC3130_StrokeInit(void)
{
    mgc_stroke_state = MGC_STROKE_STATE_IDLE;

    mgc_stroke_start_x = 0;
    mgc_stroke_start_y = 0;
    mgc_stroke_current_x = 0;
    mgc_stroke_current_y = 0;

    mgc_stroke_start_x_norm = 0;
    mgc_stroke_start_y_norm = 0;
    mgc_stroke_current_x_norm = 0;
    mgc_stroke_current_y_norm = 0;

    mgc_stroke_last_x = 0;
    mgc_stroke_last_y = 0;
    mgc_stroke_last_x_norm = 0;
    mgc_stroke_last_y_norm = 0;
    mgc_stroke_fire_x = 0;
    mgc_stroke_fire_y = 0;
    mgc_stroke_fire_x_norm = 0;
    mgc_stroke_fire_y_norm = 0;

    mgc_stroke_dx = 0;
    mgc_stroke_dy = 0;
    mgc_stroke_abs_dx = 0;
    mgc_stroke_abs_dy = 0;
    mgc_stroke_major_delta = 0;
    mgc_stroke_minor_delta = 0;
    mgc_stroke_speed_per_sec = 0;
    mgc_stroke_confidence_permil = 0;

    mgc_stroke_candidate_dir = MGC3130_WORK_MODE_NONE;
    mgc_stroke_last_dir = MGC3130_WORK_MODE_NONE;
    mgc_stroke_note = 0;
    mgc_stroke_velocity = 0;
    mgc_stroke_changed_flag = 0;

    mgc_stroke_event_seq = 0;
    mgc_stroke_fire_count = 0;
    mgc_stroke_rearm_count = 0;
    mgc_stroke_reset_count = 0;
    mgc_stroke_low_confidence_count = 0;
    mgc_stroke_low_speed_count = 0;
    mgc_stroke_same_continue_suppress_count = 0;
    mgc_stroke_interval_suppress_count = 0;
    mgc_stroke_axis_reject_count = 0;
    mgc_stroke_enter_wait_ms = 0;
    mgc_stroke_min_duration_reject_count = 0;
    mgc_stroke_arm_start_reject_count = 0;
    mgc_stroke_lock_hold_wait_count = 0;
    mgc_stroke_motion_settle_sample = 0;
    mgc_stroke_motion_settle_count = 0;
    mgc_stroke_reacquire_jump_count = 0;

    mgc_stroke_enter_start_tick = 0;
    mgc_stroke_start_tick = 0;
    mgc_stroke_last_update_tick = 0;
    mgc_stroke_last_fire_tick = 0;
    mgc_stroke_quiet_ms = 0;
    mgc_stroke_sample_count = 0;
    mgc_stroke_path_length = 0;
    mgc_stroke_session_fired = 0;

    mgc_stroke_opposite_fire_count = 0;
    mgc_stroke_opposite_reject_count = 0;

    mgc_stroke_edge_zone = MGC3130_WORK_MODE_NONE;
    mgc_stroke_edge_candidate_dir = MGC3130_WORK_MODE_NONE;
    mgc_stroke_edge_fire_dir = MGC3130_WORK_MODE_NONE;
    mgc_stroke_edge_wait_count = 0;
    mgc_stroke_edge_fire_count = 0;
    mgc_stroke_edge_reject_count = 0;
    mgc_stroke_edge_fallback_fire_count = 0;

    mgc_ai_candidate_dir = MGC3130_WORK_MODE_NONE;
    mgc_ai_result_dir = MGC3130_WORK_MODE_NONE;
    mgc_ai_score = 0;
    mgc_ai_confidence_permil = 0;
    mgc_ai_straightness_permil = 0;
    mgc_ai_path_length = 0;
    mgc_ai_speed_per_sec = 0;
}

void MGC3130_ClearStrokeChangedFlag(void)
{
    mgc_stroke_changed_flag = 0;
}

void MGC3130_StrokeReset(void)
{
    mgc_stroke_state = MGC_STROKE_STATE_IDLE;

    mgc_stroke_start_x = 0;
    mgc_stroke_start_y = 0;
    mgc_stroke_current_x = 0;
    mgc_stroke_current_y = 0;

    mgc_stroke_start_x_norm = 0;
    mgc_stroke_start_y_norm = 0;
    mgc_stroke_current_x_norm = 0;
    mgc_stroke_current_y_norm = 0;

    mgc_stroke_last_x = 0;
    mgc_stroke_last_y = 0;
    mgc_stroke_last_x_norm = 0;
    mgc_stroke_last_y_norm = 0;
    mgc_stroke_fire_x = 0;
    mgc_stroke_fire_y = 0;
    mgc_stroke_fire_x_norm = 0;
    mgc_stroke_fire_y_norm = 0;

    mgc_stroke_dx = 0;
    mgc_stroke_dy = 0;
    mgc_stroke_abs_dx = 0;
    mgc_stroke_abs_dy = 0;
    mgc_stroke_major_delta = 0;
    mgc_stroke_minor_delta = 0;
    mgc_stroke_speed_per_sec = 0;
    mgc_stroke_confidence_permil = 0;

    mgc_stroke_candidate_dir = MGC3130_WORK_MODE_NONE;
    mgc_stroke_edge_zone = MGC3130_WORK_MODE_NONE;
    mgc_stroke_edge_candidate_dir = MGC3130_WORK_MODE_NONE;
    mgc_stroke_edge_fire_dir = MGC3130_WORK_MODE_NONE;

    mgc_stroke_start_tick = 0;
    mgc_stroke_last_update_tick = 0;
    mgc_stroke_quiet_ms = 0;
    mgc_stroke_sample_count = 0;
    mgc_stroke_path_length = 0;
    mgc_stroke_enter_start_tick = 0;
    mgc_stroke_enter_wait_ms = 0;
    mgc_stroke_motion_settle_sample = 0;

    mgc_ai_candidate_dir = MGC3130_WORK_MODE_NONE;
    mgc_ai_result_dir = MGC3130_WORK_MODE_NONE;
    mgc_ai_score = 0;
    mgc_ai_confidence_permil = 0;
    mgc_ai_straightness_permil = 0;
    mgc_ai_path_length = 0;
    mgc_ai_speed_per_sec = 0;

    mgc_stroke_session_fired = 0;
    mgc_stroke_reset_count++;
}

static uint8_t MGC3130_StrokeInputGone(void)
{
    /*
       One-shot display mode:
       After one stroke has fired, do not reset/re-arm on a very short LEAVE blip.
       MGC3130 can briefly lose the hand while the palm is still passing over the board;
       immediate reset here would allow a second note in the same physical swipe.
    */
    if (mgc_stroke_session_fired != 0U)
    {
        if (mgc_input_lost_ms >= MGC_STROKE_INPUT_LOST_RESET_MS)
        {
            return 1U;
        }

        return 0U;
    }

    if (mgc_input_active == 0)
    {
        return 1U;
    }

    if (mgc_input_event == MGC3130_INPUT_EVENT_LEAVE)
    {
        return 1U;
    }

    if (mgc_input_lost_ms >= MGC_STROKE_INPUT_LOST_RESET_MS)
    {
        return 1U;
    }

    return 0U;
}

static uint32_t MGC3130_StrokeScaleX(uint16_t x)
{
    return (((uint32_t)x) * MGC_STROKE_X_SCALE_Q10) / 1024U;
}

static uint32_t MGC3130_StrokeScaleY(uint16_t y)
{
    return (((uint32_t)y) * MGC_STROKE_Y_SCALE_Q10) / 1024U;
}

static uint8_t MGC3130_StrokeDirInEdge(uint8_t dir, uint16_t x, uint16_t y)
{
    switch (dir)
    {
        case MGC3130_WORK_MODE_LEFT:
            return (x <= MGC_STROKE_EDGE_LEFT_MAX) ? 1U : 0U;

        case MGC3130_WORK_MODE_RIGHT:
            return (x >= MGC_STROKE_EDGE_RIGHT_MIN) ? 1U : 0U;

        case MGC3130_WORK_MODE_UP:
            return (y >= MGC_STROKE_EDGE_UP_MIN) ? 1U : 0U;

        case MGC3130_WORK_MODE_DOWN:
            return (y <= MGC_STROKE_EDGE_DOWN_MAX) ? 1U : 0U;

        default:
            return 0U;
    }
}

static uint8_t MGC3130_StrokeGetEdgeZone(uint16_t x, uint16_t y, uint8_t preferred_dir)
{
    if ((preferred_dir != MGC3130_WORK_MODE_NONE) &&
        (MGC3130_StrokeDirInEdge(preferred_dir, x, y) != 0U))
    {
        return preferred_dir;
    }

    if (x <= MGC_STROKE_EDGE_LEFT_MAX)
    {
        return MGC3130_WORK_MODE_LEFT;
    }

    if (x >= MGC_STROKE_EDGE_RIGHT_MIN)
    {
        return MGC3130_WORK_MODE_RIGHT;
    }

    if (y >= MGC_STROKE_EDGE_UP_MIN)
    {
        return MGC3130_WORK_MODE_UP;
    }

    if (y <= MGC_STROKE_EDGE_DOWN_MAX)
    {
        return MGC3130_WORK_MODE_DOWN;
    }

    return MGC3130_WORK_MODE_NONE;
}

static uint32_t MGC3130_StrokeMajorForDir(uint8_t dir, uint32_t abs_dx, uint32_t abs_dy)
{
    if ((dir == MGC3130_WORK_MODE_LEFT) ||
        (dir == MGC3130_WORK_MODE_RIGHT))
    {
        return abs_dx;
    }

    if ((dir == MGC3130_WORK_MODE_UP) ||
        (dir == MGC3130_WORK_MODE_DOWN))
    {
        return abs_dy;
    }

    return 0U;
}

static uint8_t MGC3130_StrokeGetEdgeConfirmedDir(uint8_t ai_dir)
{
    int32_t raw_dx;
    int32_t raw_dy;
    uint32_t raw_abs_dx;
    uint32_t raw_abs_dy;

    raw_dx = (int32_t)mgc_stroke_current_x - (int32_t)mgc_stroke_start_x;
    raw_dy = (int32_t)mgc_stroke_current_y - (int32_t)mgc_stroke_start_y;

    raw_abs_dx = (uint32_t)MGC_Abs32(raw_dx);
    raw_abs_dy = (uint32_t)MGC_Abs32(raw_dy);

    mgc_stroke_edge_zone = MGC3130_StrokeGetEdgeZone(mgc_stroke_current_x,
                                                     mgc_stroke_current_y,
                                                     ai_dir);

    /* Horizontal guard:
       When the raw trajectory is already X-dominant, do not allow an early
       UP/DOWN edge to fire.  Wait until the hand reaches the LEFT/RIGHT edge.
       This is the main protection for LEFT/RIGHT being stolen by UP/DOWN. */
    if ((raw_abs_dx >= MGC_STROKE_EDGE_HORIZONTAL_GUARD_DELTA) &&
        ((raw_abs_dx * 100U) >= (raw_abs_dy * MGC_STROKE_EDGE_HORIZONTAL_GUARD_RATIO)))
    {
        if ((raw_dx > 0) &&
            (raw_abs_dx >= MGC_STROKE_EDGE_MIN_DELTA_X) &&
            (MGC3130_StrokeDirInEdge(MGC3130_WORK_MODE_RIGHT, mgc_stroke_current_x, mgc_stroke_current_y) != 0U))
        {
            return MGC3130_WORK_MODE_RIGHT;
        }

        if ((raw_dx < 0) &&
            (raw_abs_dx >= MGC_STROKE_EDGE_MIN_DELTA_X) &&
            (MGC3130_StrokeDirInEdge(MGC3130_WORK_MODE_LEFT, mgc_stroke_current_x, mgc_stroke_current_y) != 0U))
        {
            return MGC3130_WORK_MODE_LEFT;
        }

        return MGC3130_WORK_MODE_NONE;
    }

    /* Best path: trajectory direction and border zone agree.
       Vertical needs an extra raw-axis check so a horizontal swipe with Y drift
       cannot fire UP/DOWN just because it temporarily touches the top/bottom edge. */
    if ((ai_dir != MGC3130_WORK_MODE_NONE) &&
        (MGC3130_StrokeDirInEdge(ai_dir, mgc_stroke_current_x, mgc_stroke_current_y) != 0U))
    {
        if (((ai_dir == MGC3130_WORK_MODE_RIGHT) && (raw_dx > 0) && (raw_abs_dx >= MGC_STROKE_EDGE_MIN_DELTA_X)) ||
            ((ai_dir == MGC3130_WORK_MODE_LEFT)  && (raw_dx < 0) && (raw_abs_dx >= MGC_STROKE_EDGE_MIN_DELTA_X)) ||
            ((ai_dir == MGC3130_WORK_MODE_UP)    && (raw_dy > 0) && (raw_abs_dy >= MGC_STROKE_EDGE_MIN_DELTA_Y) &&
             ((raw_abs_dy * 100U) >= (raw_abs_dx * MGC_STROKE_EDGE_VERTICAL_RATIO))) ||
            ((ai_dir == MGC3130_WORK_MODE_DOWN)  && (raw_dy < 0) && (raw_abs_dy >= MGC_STROKE_EDGE_MIN_DELTA_Y) &&
             ((raw_abs_dy * 100U) >= (raw_abs_dx * MGC_STROKE_EDGE_VERTICAL_RATIO))))
        {
            return ai_dir;
        }
    }

    /* Border correction path: if the final edge is clear, use it to correct
       an occasional axis-stealing error from the trajectory classifier.
       LEFT/RIGHT correction is checked before UP/DOWN correction. */
    if ((raw_dx > 0) &&
        (raw_abs_dx >= MGC_STROKE_EDGE_MIN_DELTA_X) &&
        (MGC3130_StrokeDirInEdge(MGC3130_WORK_MODE_RIGHT, mgc_stroke_current_x, mgc_stroke_current_y) != 0U))
    {
        return MGC3130_WORK_MODE_RIGHT;
    }

    if ((raw_dx < 0) &&
        (raw_abs_dx >= MGC_STROKE_EDGE_MIN_DELTA_X) &&
        (MGC3130_StrokeDirInEdge(MGC3130_WORK_MODE_LEFT, mgc_stroke_current_x, mgc_stroke_current_y) != 0U))
    {
        return MGC3130_WORK_MODE_LEFT;
    }

    if ((raw_dy > 0) &&
        (raw_abs_dy >= MGC_STROKE_EDGE_MIN_DELTA_Y) &&
        ((raw_abs_dy * 100U) >= (raw_abs_dx * MGC_STROKE_EDGE_VERTICAL_RATIO)) &&
        (MGC3130_StrokeDirInEdge(MGC3130_WORK_MODE_UP, mgc_stroke_current_x, mgc_stroke_current_y) != 0U))
    {
        return MGC3130_WORK_MODE_UP;
    }

    if ((raw_dy < 0) &&
        (raw_abs_dy >= MGC_STROKE_EDGE_MIN_DELTA_Y) &&
        ((raw_abs_dy * 100U) >= (raw_abs_dx * MGC_STROKE_EDGE_VERTICAL_RATIO)) &&
        (MGC3130_StrokeDirInEdge(MGC3130_WORK_MODE_DOWN, mgc_stroke_current_x, mgc_stroke_current_y) != 0U))
    {
        return MGC3130_WORK_MODE_DOWN;
    }

    return MGC3130_WORK_MODE_NONE;
}

static uint8_t MGC3130_StrokeGetFallbackDir(uint8_t ai_dir, uint32_t duration_ms)
{
    if (duration_ms < MGC_STROKE_EDGE_FALLBACK_MS)
    {
        return MGC3130_WORK_MODE_NONE;
    }

    if ((ai_dir == MGC3130_WORK_MODE_RIGHT) ||
        (ai_dir == MGC3130_WORK_MODE_LEFT))
    {
        if (mgc_stroke_abs_dx >= MGC_STROKE_EDGE_FALLBACK_DELTA_X)
        {
            return ai_dir;
        }
    }
    else if ((ai_dir == MGC3130_WORK_MODE_UP) ||
             (ai_dir == MGC3130_WORK_MODE_DOWN))
    {
        if ((mgc_stroke_abs_dy >= MGC_STROKE_EDGE_FALLBACK_DELTA_Y) &&
            ((mgc_stroke_abs_dy * 100U) >=
             (mgc_stroke_abs_dx * MGC_STROKE_EDGE_FALLBACK_VERTICAL_RATIO)))
        {
            return ai_dir;
        }
    }

    return MGC3130_WORK_MODE_NONE;
}

static void MGC3130_StrokeArm(uint16_t x, uint16_t y, uint32_t now_tick)
{
    mgc_stroke_state = MGC_STROKE_STATE_ARMED;

    mgc_stroke_start_x = x;
    mgc_stroke_start_y = y;
    mgc_stroke_current_x = x;
    mgc_stroke_current_y = y;

    mgc_stroke_start_x_norm = MGC3130_StrokeScaleX(x);
    mgc_stroke_start_y_norm = MGC3130_StrokeScaleY(y);
    mgc_stroke_current_x_norm = mgc_stroke_start_x_norm;
    mgc_stroke_current_y_norm = mgc_stroke_start_y_norm;

    mgc_stroke_last_x = x;
    mgc_stroke_last_y = y;
    mgc_stroke_last_x_norm = mgc_stroke_current_x_norm;
    mgc_stroke_last_y_norm = mgc_stroke_current_y_norm;

    mgc_stroke_dx = 0;
    mgc_stroke_dy = 0;
    mgc_stroke_abs_dx = 0;
    mgc_stroke_abs_dy = 0;
    mgc_stroke_major_delta = 0;
    mgc_stroke_minor_delta = 0;
    mgc_stroke_speed_per_sec = 0;
    mgc_stroke_confidence_permil = 0;
    mgc_stroke_candidate_dir = MGC3130_WORK_MODE_NONE;
    mgc_stroke_edge_zone = MGC3130_StrokeGetEdgeZone(x, y, MGC3130_WORK_MODE_NONE);
    mgc_stroke_edge_candidate_dir = MGC3130_WORK_MODE_NONE;
    mgc_stroke_edge_fire_dir = MGC3130_WORK_MODE_NONE;

    mgc_stroke_start_tick = 0;
    mgc_stroke_last_update_tick = now_tick;
    mgc_stroke_quiet_ms = 0;
    mgc_stroke_sample_count = 0;
    mgc_stroke_path_length = 0;

    mgc_ai_result_dir = MGC3130_WORK_MODE_NONE;
    mgc_ai_candidate_dir = MGC3130_WORK_MODE_NONE;
    mgc_ai_score = 0;
}

static void MGC3130_StrokeStartMotionSettle(uint32_t now_tick)
{
    mgc_stroke_state = MGC_STROKE_STATE_MOTION_SETTLE;
    mgc_stroke_motion_settle_sample = 0;
    mgc_stroke_start_tick = 0;
    mgc_stroke_last_update_tick = now_tick;
    mgc_stroke_quiet_ms = 0;
    mgc_stroke_sample_count = 0;
    mgc_stroke_path_length = 0;
    mgc_stroke_candidate_dir = MGC3130_WORK_MODE_NONE;
    mgc_stroke_motion_settle_count++;
}

static void MGC3130_StrokeStartTracking(uint16_t x, uint16_t y, uint32_t now_tick)
{
    mgc_stroke_state = MGC_STROKE_STATE_TRACKING;

    /*
       Keep the original ARMED anchor as stroke start.
       The previous version reset the start point to the current sample after
       MOTION_SETTLE, which discarded the first part of a fast vertical swipe.
       On this board the Y travel is shorter, so losing the first segment makes
       UP/DOWN fail easily.
    */
    mgc_stroke_current_x = x;
    mgc_stroke_current_y = y;
    mgc_stroke_current_x_norm = MGC3130_StrokeScaleX(x);
    mgc_stroke_current_y_norm = MGC3130_StrokeScaleY(y);

    mgc_stroke_last_x = x;
    mgc_stroke_last_y = y;
    mgc_stroke_last_x_norm = mgc_stroke_current_x_norm;
    mgc_stroke_last_y_norm = mgc_stroke_current_y_norm;

    mgc_stroke_dx = 0;
    mgc_stroke_dy = 0;
    mgc_stroke_abs_dx = 0;
    mgc_stroke_abs_dy = 0;
    mgc_stroke_major_delta = 0;
    mgc_stroke_minor_delta = 0;
    mgc_stroke_speed_per_sec = 0;
    mgc_stroke_confidence_permil = 0;
    mgc_stroke_candidate_dir = MGC3130_WORK_MODE_NONE;

    mgc_stroke_start_tick = now_tick;
    mgc_stroke_last_update_tick = now_tick;
    mgc_stroke_quiet_ms = 0;
    mgc_stroke_sample_count = 1;
    mgc_stroke_path_length = 0;
    mgc_stroke_motion_settle_sample = 0;
}

static uint8_t MGC3130_StrokeGetDirection(int32_t dx,
                                          int32_t dy,
                                          uint32_t min_delta_x,
                                          uint32_t min_delta_y,
                                          uint32_t duration_ms,
                                          uint32_t path_length,
                                          uint16_t *confidence_out,
                                          uint32_t *major_out,
                                          uint32_t *minor_out)
{
    uint32_t abs_dx;
    uint32_t abs_dy;
    uint32_t major;
    uint32_t minor;
    uint32_t confidence;
    uint32_t straightness;
    uint32_t speed;
    uint32_t min_delta;
    uint32_t soft_min_delta;
    uint32_t confidence_floor;
    uint32_t straightness_floor;
    uint32_t score_min;
    uint32_t down_delta;
    uint16_t score;
    uint8_t candidate_dir;

    abs_dx = (uint32_t)MGC_Abs32(dx);
    abs_dy = (uint32_t)MGC_Abs32(dy);

    if ((abs_dx >= MGC_STROKE_HORIZONTAL_RESCUE_DELTA) &&
        ((abs_dy * 100U) <= (abs_dx * MGC_STROKE_HORIZONTAL_RESCUE_RATIO)))
    {
        major = abs_dx;
        minor = abs_dy;
        min_delta = min_delta_x;
        confidence_floor = MGC_AI_CONFIDENCE_FLOOR_X;
        straightness_floor = MGC_AI_STRAIGHTNESS_FLOOR_X;
        score_min = MGC_AI_SCORE_MIN_X;
        candidate_dir = (dx > 0) ? MGC3130_WORK_MODE_RIGHT : MGC3130_WORK_MODE_LEFT;
    }
    else if ((abs_dy >= abs_dx) ||
             ((abs_dy * MGC_STROKE_VERTICAL_PRIORITY_DEN) >=
              (abs_dx * MGC_STROKE_VERTICAL_PRIORITY_NUM)))
    {
        major = abs_dy;
        minor = abs_dx;
        min_delta = min_delta_y;
        confidence_floor = MGC_AI_CONFIDENCE_FLOOR_Y;
        straightness_floor = MGC_AI_STRAIGHTNESS_FLOOR_Y;
        score_min = MGC_AI_SCORE_MIN_Y;
        candidate_dir = (dy > 0) ? MGC3130_WORK_MODE_UP : MGC3130_WORK_MODE_DOWN;
    }
    else
    {
        major = abs_dx;
        minor = abs_dy;
        min_delta = min_delta_x;
        confidence_floor = MGC_AI_CONFIDENCE_FLOOR_X;
        straightness_floor = MGC_AI_STRAIGHTNESS_FLOOR_X;
        score_min = MGC_AI_SCORE_MIN_X;
        candidate_dir = (dx > 0) ? MGC3130_WORK_MODE_RIGHT : MGC3130_WORK_MODE_LEFT;
    }

    if (candidate_dir == MGC3130_WORK_MODE_DOWN)
    {
        down_delta = (min_delta * MGC_STROKE_DOWN_DELTA_NUM) / MGC_STROKE_DOWN_DELTA_DEN;
        if (down_delta < MGC_STROKE_DOWN_DELTA_FLOOR)
        {
            down_delta = MGC_STROKE_DOWN_DELTA_FLOOR;
        }
        min_delta = down_delta;
        confidence_floor = MGC_AI_CONFIDENCE_FLOOR_DOWN;
        straightness_floor = MGC_AI_STRAIGHTNESS_FLOOR_DOWN;
        score_min = MGC_AI_SCORE_MIN_DOWN;
    }

    /*
       Vertical capture path: if the scaled Y displacement is already clear,
       keep it as UP/DOWN even when X drift is not small.  This matches the
       actual demo motion: a whole-palm vertical swipe often has side drift.
    */
    if ((candidate_dir == MGC3130_WORK_MODE_UP) ||
        (candidate_dir == MGC3130_WORK_MODE_DOWN))
    {
        if (major >= MGC_STROKE_VERTICAL_FORCE_DELTA)
        {
            if (confidence_floor > 150U)
            {
                confidence_floor = 150U;
            }
            if (straightness_floor > 60U)
            {
                straightness_floor = 60U;
            }
            if (score_min > 8U)
            {
                score_min = 8U;
            }
        }
    }

    if (major_out != 0)
    {
        *major_out = major;
    }

    if (minor_out != 0)
    {
        *minor_out = minor;
    }

    if (duration_ms == 0U)
    {
        duration_ms = 1U;
    }

    if (path_length < major)
    {
        path_length = major;
    }

    confidence = (major * 1000U) / (major + minor + 1U);
    straightness = (major * 1000U) / (path_length + 1U);
    speed = (major * 1000U) / duration_ms;

    if (confidence_out != 0)
    {
        *confidence_out = (uint16_t)confidence;
    }

    mgc_ai_candidate_dir = candidate_dir;
    mgc_ai_result_dir = MGC3130_WORK_MODE_NONE;
    mgc_ai_confidence_permil = (uint16_t)confidence;
    mgc_ai_straightness_permil = (uint16_t)straightness;
    mgc_ai_path_length = path_length;
    mgc_ai_speed_per_sec = speed;
    mgc_ai_score = 0;

    soft_min_delta = (min_delta * MGC_AI_MIN_DELTA_FACTOR_NUM) / MGC_AI_MIN_DELTA_FACTOR_DEN;

    if (major < soft_min_delta)
    {
        mgc_ai_reject_delta_count++;
        mgc_stroke_axis_reject_count++;
        return MGC3130_WORK_MODE_NONE;
    }

    if (confidence < confidence_floor)
    {
        mgc_stroke_low_confidence_count++;
        return MGC3130_WORK_MODE_NONE;
    }

    if (straightness < straightness_floor)
    {
        mgc_ai_reject_straight_count++;
        return MGC3130_WORK_MODE_NONE;
    }

    if (speed < MGC_STROKE_MIN_SPEED_PER_SEC)
    {
        mgc_stroke_low_speed_count++;
        return MGC3130_WORK_MODE_NONE;
    }

    score = 0;

    score += MGC_AI_ScoreRangeU16(major,
                                  soft_min_delta,
                                  min_delta + (min_delta / 2U),
                                  35U);

    score += MGC_AI_ScoreRangeU16(confidence,
                                  confidence_floor,
                                  MGC_AI_CONFIDENCE_HIGH,
                                  25U);

    score += MGC_AI_ScoreRangeU16(straightness,
                                  straightness_floor,
                                  MGC_AI_STRAIGHTNESS_HIGH,
                                  20U);

    score += MGC_AI_ScoreRangeU16(speed,
                                  MGC_STROKE_MIN_SPEED_PER_SEC,
                                  MGC_AI_SPEED_HIGH_PER_SEC,
                                  20U);

    mgc_ai_score = score;

    if (score < score_min)
    {
        mgc_ai_reject_score_count++;
        return MGC3130_WORK_MODE_NONE;
    }

    mgc_ai_result_dir = candidate_dir;
    mgc_ai_accept_count++;

    return candidate_dir;
}

static uint8_t MGC3130_StrokeGetNoteFromDir(uint8_t dir)
{
    switch (dir)
    {
        case MGC3130_WORK_MODE_RIGHT:
            return 60;

        case MGC3130_WORK_MODE_LEFT:
            return 62;

        case MGC3130_WORK_MODE_UP:
            return 64;

        case MGC3130_WORK_MODE_DOWN:
            return 65;

        default:
            return 0;
    }
}

static uint8_t MGC3130_StrokeGetVelocityFromSpeed(uint32_t speed_per_sec)
{
    uint32_t velocity;

    if (speed_per_sec <= MGC_STROKE_VELOCITY_LOW_SPEED)
    {
        velocity = MGC_STROKE_VELOCITY_MIN;
    }
    else if (speed_per_sec < MGC_STROKE_VELOCITY_MID_SPEED)
    {
        velocity = MGC_STROKE_VELOCITY_MIN +
                   ((speed_per_sec - MGC_STROKE_VELOCITY_LOW_SPEED) *
                    (MGC_STROKE_VELOCITY_MID - MGC_STROKE_VELOCITY_MIN)) /
                   (MGC_STROKE_VELOCITY_MID_SPEED - MGC_STROKE_VELOCITY_LOW_SPEED);
    }
    else if (speed_per_sec < MGC_STROKE_VELOCITY_HIGH_SPEED)
    {
        velocity = MGC_STROKE_VELOCITY_MID +
                   ((speed_per_sec - MGC_STROKE_VELOCITY_MID_SPEED) *
                    (MGC_STROKE_VELOCITY_MAX - MGC_STROKE_VELOCITY_MID)) /
                   (MGC_STROKE_VELOCITY_HIGH_SPEED - MGC_STROKE_VELOCITY_MID_SPEED);
    }
    else
    {
        velocity = MGC_STROKE_VELOCITY_MAX;
    }

    if (velocity > 127U)
    {
        velocity = 127U;
    }

    return (uint8_t)velocity;
}

static void MGC3130_StrokeFire(uint8_t dir, uint32_t speed_per_sec, uint32_t now_tick)
{
    uint8_t note;
    uint8_t velocity;

    if ((mgc_stroke_last_fire_tick != 0U) &&
        ((now_tick - mgc_stroke_last_fire_tick) < MGC_STROKE_GLOBAL_MIN_INTERVAL_MS))
    {
        mgc_stroke_interval_suppress_count++;
        return;
    }

    note = MGC3130_StrokeGetNoteFromDir(dir);

    if (note == 0)
    {
        return;
    }

    velocity = MGC3130_StrokeGetVelocityFromSpeed(speed_per_sec);

    mgc_stroke_last_dir = dir;
    mgc_stroke_note = note;
    mgc_stroke_velocity = velocity;
    mgc_stroke_last_fire_tick = now_tick;

    mgc_stroke_fire_x = mgc_stroke_current_x;
    mgc_stroke_fire_y = mgc_stroke_current_y;
    mgc_stroke_fire_x_norm = mgc_stroke_current_x_norm;
    mgc_stroke_fire_y_norm = mgc_stroke_current_y_norm;

    mgc_stroke_state = MGC_STROKE_STATE_LOCKED;
    mgc_stroke_quiet_ms = 0;
    mgc_stroke_path_length = 0;
    mgc_stroke_session_fired = 1U;

    mgc_stroke_changed_flag = 1;
    mgc_stroke_event_seq++;
    mgc_stroke_fire_count++;
}

void MGC3130_StrokeProcess(void)
{
    uint32_t now_tick;
    uint32_t dt_ms;
    uint32_t step_delta;
    uint32_t duration_ms;
    uint32_t lock_elapsed_ms;
    uint8_t dir;
    uint8_t edge_dir;
    uint8_t fallback_dir;
    uint16_t confidence;
    uint32_t major;
    uint32_t minor;
    uint32_t edge_major;

    now_tick = HAL_GetTick();

    if (MGC3130_StrokeInputGone() != 0)
    {
        mgc_stroke_enter_start_tick = 0;
        mgc_stroke_enter_wait_ms = 0;

        if (mgc_stroke_state != MGC_STROKE_STATE_IDLE)
        {
            MGC3130_StrokeReset();
        }

        return;
    }

    if (mgc_have_xyz == 0)
    {
        return;
    }

    mgc_stroke_current_x = mgc_last_x;
    mgc_stroke_current_y = mgc_last_y;
    mgc_stroke_current_x_norm = MGC3130_StrokeScaleX(mgc_stroke_current_x);
    mgc_stroke_current_y_norm = MGC3130_StrokeScaleY(mgc_stroke_current_y);

    if (mgc_stroke_state == MGC_STROKE_STATE_IDLE)
    {
        if (mgc_stroke_enter_start_tick == 0U)
        {
            mgc_stroke_enter_start_tick = now_tick;
            mgc_stroke_enter_wait_ms = 0;

            mgc_stroke_last_x = mgc_stroke_current_x;
            mgc_stroke_last_y = mgc_stroke_current_y;
            mgc_stroke_last_x_norm = mgc_stroke_current_x_norm;
            mgc_stroke_last_y_norm = mgc_stroke_current_y_norm;
            mgc_stroke_last_update_tick = now_tick;
            return;
        }

        mgc_stroke_enter_wait_ms = now_tick - mgc_stroke_enter_start_tick;

        if (mgc_stroke_enter_wait_ms < MGC_STROKE_ENTER_SETTLE_MS)
        {
            mgc_stroke_last_x = mgc_stroke_current_x;
            mgc_stroke_last_y = mgc_stroke_current_y;
            mgc_stroke_last_x_norm = mgc_stroke_current_x_norm;
            mgc_stroke_last_y_norm = mgc_stroke_current_y_norm;
            mgc_stroke_last_update_tick = now_tick;
            return;
        }

        MGC3130_StrokeArm(mgc_stroke_current_x, mgc_stroke_current_y, now_tick);
        return;
    }

    dt_ms = now_tick - mgc_stroke_last_update_tick;

    if (dt_ms == 0U)
    {
        dt_ms = 1U;
    }

    step_delta =
        (uint32_t)MGC_Abs32((int32_t)mgc_stroke_current_x_norm - (int32_t)mgc_stroke_last_x_norm) +
        (uint32_t)MGC_Abs32((int32_t)mgc_stroke_current_y_norm - (int32_t)mgc_stroke_last_y_norm);

    if (mgc_stroke_state == MGC_STROKE_STATE_ARMED)
    {
        mgc_stroke_dx = (int32_t)mgc_stroke_current_x_norm - (int32_t)mgc_stroke_last_x_norm;
        mgc_stroke_dy = (int32_t)mgc_stroke_current_y_norm - (int32_t)mgc_stroke_last_y_norm;

        mgc_stroke_abs_dx = (uint32_t)MGC_Abs32(mgc_stroke_dx);
        mgc_stroke_abs_dy = (uint32_t)MGC_Abs32(mgc_stroke_dy);
        mgc_stroke_major_delta = (mgc_stroke_abs_dx >= mgc_stroke_abs_dy) ? mgc_stroke_abs_dx : mgc_stroke_abs_dy;
        mgc_stroke_minor_delta = (mgc_stroke_abs_dx >= mgc_stroke_abs_dy) ? mgc_stroke_abs_dy : mgc_stroke_abs_dx;
        mgc_stroke_candidate_dir = MGC3130_WORK_MODE_NONE;

        if (step_delta >= MGC_STROKE_REACQUIRE_JUMP_DELTA)
        {
            mgc_stroke_reacquire_jump_count++;
            MGC3130_StrokeStartMotionSettle(now_tick);
        }
        else if (step_delta >= MGC_STROKE_ARM_MOTION_STEP_DELTA)
        {
            MGC3130_StrokeStartMotionSettle(now_tick);
        }
        else
        {
            mgc_stroke_arm_start_reject_count++;
        }

        mgc_stroke_last_x = mgc_stroke_current_x;
        mgc_stroke_last_y = mgc_stroke_current_y;
        mgc_stroke_last_x_norm = mgc_stroke_current_x_norm;
        mgc_stroke_last_y_norm = mgc_stroke_current_y_norm;
        mgc_stroke_last_update_tick = now_tick;
        return;
    }

    if (mgc_stroke_state == MGC_STROKE_STATE_MOTION_SETTLE)
    {
        if (step_delta >= MGC_STROKE_REACQUIRE_JUMP_DELTA)
        {
            mgc_stroke_reacquire_jump_count++;
            mgc_stroke_motion_settle_sample = 0;
        }
        else if (mgc_stroke_motion_settle_sample < MGC_STROKE_MOTION_SETTLE_SAMPLES)
        {
            mgc_stroke_motion_settle_sample++;
        }

        mgc_stroke_dx = 0;
        mgc_stroke_dy = 0;
        mgc_stroke_abs_dx = 0;
        mgc_stroke_abs_dy = 0;
        mgc_stroke_major_delta = step_delta;
        mgc_stroke_minor_delta = 0;
        mgc_stroke_confidence_permil = 0;
        mgc_stroke_speed_per_sec = 0;
        mgc_stroke_candidate_dir = MGC3130_WORK_MODE_NONE;

        if (mgc_stroke_motion_settle_sample >= MGC_STROKE_MOTION_SETTLE_SAMPLES)
        {
            MGC3130_StrokeStartTracking(mgc_stroke_current_x, mgc_stroke_current_y, now_tick);
        }

        mgc_stroke_last_x = mgc_stroke_current_x;
        mgc_stroke_last_y = mgc_stroke_current_y;
        mgc_stroke_last_x_norm = mgc_stroke_current_x_norm;
        mgc_stroke_last_y_norm = mgc_stroke_current_y_norm;
        mgc_stroke_last_update_tick = now_tick;
        return;
    }

    if ((mgc_stroke_state == MGC_STROKE_STATE_TRACKING) &&
        (step_delta >= MGC_STROKE_REACQUIRE_JUMP_DELTA))
    {
        mgc_stroke_reacquire_jump_count++;
        MGC3130_StrokeArm(mgc_stroke_current_x, mgc_stroke_current_y, now_tick);

        mgc_stroke_last_x = mgc_stroke_current_x;
        mgc_stroke_last_y = mgc_stroke_current_y;
        mgc_stroke_last_x_norm = mgc_stroke_current_x_norm;
        mgc_stroke_last_y_norm = mgc_stroke_current_y_norm;
        mgc_stroke_last_update_tick = now_tick;
        return;
    }

    if (mgc_stroke_sample_count < 0xFFFFFFFFU)
    {
        mgc_stroke_sample_count++;
    }

    if (mgc_stroke_state == MGC_STROKE_STATE_TRACKING)
    {
        if (mgc_stroke_path_length <= (0xFFFFFFFFU - step_delta))
        {
            mgc_stroke_path_length += step_delta;
        }

        mgc_stroke_dx = (int32_t)mgc_stroke_current_x_norm - (int32_t)mgc_stroke_start_x_norm;
        mgc_stroke_dy = (int32_t)mgc_stroke_current_y_norm - (int32_t)mgc_stroke_start_y_norm;

        mgc_stroke_abs_dx = (uint32_t)MGC_Abs32(mgc_stroke_dx);
        mgc_stroke_abs_dy = (uint32_t)MGC_Abs32(mgc_stroke_dy);

        duration_ms = now_tick - mgc_stroke_start_tick;

        if (duration_ms == 0U)
        {
            duration_ms = 1U;
        }

        confidence = 0;
        major = 0;
        minor = 0;

        dir = MGC3130_StrokeGetDirection(mgc_stroke_dx,
                                         mgc_stroke_dy,
                                         MGC_STROKE_MIN_DELTA_X,
                                         MGC_STROKE_MIN_DELTA_Y,
                                         duration_ms,
                                         mgc_stroke_path_length,
                                         &confidence,
                                         &major,
                                         &minor);

        mgc_stroke_confidence_permil = confidence;
        mgc_stroke_major_delta = major;
        mgc_stroke_minor_delta = minor;
        mgc_stroke_candidate_dir = dir;

        if (dir != MGC3130_WORK_MODE_NONE)
        {
#if (MGC_STROKE_EDGE_CONFIRM_ENABLE != 0U)
            edge_dir = MGC3130_StrokeGetEdgeConfirmedDir(dir);
            mgc_stroke_edge_candidate_dir = edge_dir;

            if (edge_dir != MGC3130_WORK_MODE_NONE)
            {
                edge_major = MGC3130_StrokeMajorForDir(edge_dir,
                                                       mgc_stroke_abs_dx,
                                                       mgc_stroke_abs_dy);

                if (edge_major == 0U)
                {
                    edge_major = mgc_stroke_major_delta;
                }

                mgc_stroke_speed_per_sec = (edge_major * 1000U) / duration_ms;

                if (mgc_stroke_sample_count >= MGC_STROKE_MIN_SAMPLE_COUNT)
                {
                    if (duration_ms < MGC_STROKE_MIN_DURATION_MS)
                    {
                        mgc_stroke_min_duration_reject_count++;
                    }
                    else if (mgc_stroke_speed_per_sec >= MGC_STROKE_MIN_SPEED_PER_SEC)
                    {
                        MGC3130_StrokeFire(edge_dir, mgc_stroke_speed_per_sec, now_tick);
                        mgc_stroke_edge_fire_dir = edge_dir;
                        mgc_stroke_edge_fire_count++;
                    }
                    else
                    {
                        mgc_stroke_low_speed_count++;
                    }
                }
            }
            else
            {
#if (MGC_STROKE_EDGE_FALLBACK_ENABLE != 0U)
                fallback_dir = MGC3130_StrokeGetFallbackDir(dir, duration_ms);

                if (fallback_dir != MGC3130_WORK_MODE_NONE)
                {
                    edge_major = MGC3130_StrokeMajorForDir(fallback_dir,
                                                           mgc_stroke_abs_dx,
                                                           mgc_stroke_abs_dy);

                    if (edge_major == 0U)
                    {
                        edge_major = mgc_stroke_major_delta;
                    }

                    mgc_stroke_speed_per_sec = (edge_major * 1000U) / duration_ms;

                    if (mgc_stroke_sample_count >= MGC_STROKE_MIN_SAMPLE_COUNT)
                    {
                        if (duration_ms < MGC_STROKE_MIN_DURATION_MS)
                        {
                            mgc_stroke_min_duration_reject_count++;
                        }
                        else if (mgc_stroke_speed_per_sec >= MGC_STROKE_MIN_SPEED_PER_SEC)
                        {
                            MGC3130_StrokeFire(fallback_dir, mgc_stroke_speed_per_sec, now_tick);
                            mgc_stroke_edge_fire_dir = fallback_dir;
                            mgc_stroke_edge_fallback_fire_count++;
                        }
                        else
                        {
                            mgc_stroke_low_speed_count++;
                        }
                    }
                }
                else
#endif
                {
                    mgc_stroke_edge_wait_count++;
                }
            }
#else
            mgc_stroke_speed_per_sec = (mgc_stroke_major_delta * 1000U) / duration_ms;

            if (mgc_stroke_sample_count >= MGC_STROKE_MIN_SAMPLE_COUNT)
            {
                if (duration_ms < MGC_STROKE_MIN_DURATION_MS)
                {
                    mgc_stroke_min_duration_reject_count++;
                }
                else if (mgc_stroke_speed_per_sec >= MGC_STROKE_MIN_SPEED_PER_SEC)
                {
                    MGC3130_StrokeFire(dir, mgc_stroke_speed_per_sec, now_tick);
                }
                else
                {
                    mgc_stroke_low_speed_count++;
                }
            }
#endif
        }
        else
        {
#if (MGC_STROKE_EDGE_CONFIRM_ENABLE != 0U)
            mgc_stroke_edge_zone = MGC3130_StrokeGetEdgeZone(mgc_stroke_current_x,
                                                             mgc_stroke_current_y,
                                                             MGC3130_WORK_MODE_NONE);
            mgc_stroke_edge_candidate_dir = MGC3130_WORK_MODE_NONE;
            mgc_stroke_edge_reject_count++;
#endif
        }

        if ((now_tick - mgc_stroke_start_tick) > MGC_STROKE_MAX_TRACK_MS)
        {
            MGC3130_StrokeArm(mgc_stroke_current_x, mgc_stroke_current_y, now_tick);
        }
    }
    else if (mgc_stroke_state == MGC_STROKE_STATE_LOCKED)
    {
        /*
           One-shot policy with auto re-arm:
           - Do not fire any second note while LOCKED.
           - Do not wait forever for MGC input_active to become 0, because this board can
             keep reporting a valid hand for a while after one swipe.
           - Re-arm from the current coordinate only after a quiet period or a max lock time.
             This prevents "one swipe gives two notes" while avoiding a dead locked state.
        */
        if (mgc_stroke_path_length <= (0xFFFFFFFFU - step_delta))
        {
            mgc_stroke_path_length += step_delta;
        }

        if (step_delta <= MGC_STROKE_QUIET_STEP_DELTA)
        {
            mgc_stroke_quiet_ms += dt_ms;
        }
        else
        {
            mgc_stroke_quiet_ms = 0;
        }

        mgc_stroke_dx = (int32_t)mgc_stroke_current_x_norm - (int32_t)mgc_stroke_fire_x_norm;
        mgc_stroke_dy = (int32_t)mgc_stroke_current_y_norm - (int32_t)mgc_stroke_fire_y_norm;
        mgc_stroke_abs_dx = (uint32_t)MGC_Abs32(mgc_stroke_dx);
        mgc_stroke_abs_dy = (uint32_t)MGC_Abs32(mgc_stroke_dy);
        mgc_stroke_major_delta = (mgc_stroke_abs_dx >= mgc_stroke_abs_dy) ? mgc_stroke_abs_dx : mgc_stroke_abs_dy;
        mgc_stroke_minor_delta = (mgc_stroke_abs_dx >= mgc_stroke_abs_dy) ? mgc_stroke_abs_dy : mgc_stroke_abs_dx;
        mgc_stroke_candidate_dir = MGC3130_WORK_MODE_NONE;
        mgc_stroke_edge_zone = MGC3130_StrokeGetEdgeZone(mgc_stroke_current_x,
                                                         mgc_stroke_current_y,
                                                         mgc_stroke_edge_fire_dir);
        mgc_stroke_same_continue_suppress_count++;

        lock_elapsed_ms = now_tick - mgc_stroke_last_fire_tick;

        if (lock_elapsed_ms < MGC_STROKE_LOCK_HOLD_MS)
        {
            mgc_stroke_lock_hold_wait_count++;
        }
        else if ((mgc_stroke_quiet_ms >= MGC_STROKE_QUIET_REARM_MS) ||
                 (lock_elapsed_ms >= MGC_STROKE_LOCK_MAX_MS))
        {
            MGC3130_StrokeArm(mgc_stroke_current_x, mgc_stroke_current_y, now_tick);
            mgc_stroke_rearm_count++;

            mgc_stroke_last_x = mgc_stroke_current_x;
            mgc_stroke_last_y = mgc_stroke_current_y;
            mgc_stroke_last_x_norm = mgc_stroke_current_x_norm;
            mgc_stroke_last_y_norm = mgc_stroke_current_y_norm;
            mgc_stroke_last_update_tick = now_tick;
            return;
        }
    }
    else
    {
        MGC3130_StrokeReset();
    }

    mgc_stroke_last_x = mgc_stroke_current_x;
    mgc_stroke_last_y = mgc_stroke_current_y;
    mgc_stroke_last_x_norm = mgc_stroke_current_x_norm;
    mgc_stroke_last_y_norm = mgc_stroke_current_y_norm;
    mgc_stroke_last_update_tick = now_tick;
}


/* ===================== Simple direction ===================== */

static MGC3130_Direction_t MGC3130_UpdateDirection(
    uint16_t old_x,
    uint16_t old_y,
    uint16_t old_z,
    uint16_t new_x,
    uint16_t new_y,
    uint16_t new_z
)
{
    int32_t dx;
    int32_t dy;
    int32_t dz;
    int32_t ax;
    int32_t ay;
    int32_t az;
    uint32_t now;

    now = HAL_GetTick();

    if ((now - mgc_last_dir_tick) < MGC_DIR_COOLDOWN_MS)
    {
        return mgc_last_direction;
    }

    dx = (int32_t)new_x - (int32_t)old_x;
    dy = (int32_t)new_y - (int32_t)old_y;
    dz = (int32_t)new_z - (int32_t)old_z;

    ax = MGC_Abs32(dx);
    ay = MGC_Abs32(dy);
    az = MGC_Abs32(dz);

    if ((ax < MGC_DIR_THRESHOLD_X) &&
        (ay < MGC_DIR_THRESHOLD_Y) &&
        (az < MGC_DIR_THRESHOLD_Z))
    {
        return mgc_last_direction;
    }

    mgc_last_dir_tick = now;

    if ((ax >= ay) && (ax >= az))
    {
        mgc_last_direction = (dx > 0) ? MGC3130_DIR_RIGHT : MGC3130_DIR_LEFT;
    }
    else if ((ay >= ax) && (ay >= az))
    {
        mgc_last_direction = (dy > 0) ? MGC3130_DIR_UP : MGC3130_DIR_DOWN;
    }
    else
    {
        mgc_last_direction = (dz > 0) ? MGC3130_DIR_FAR : MGC3130_DIR_NEAR;
    }

    return mgc_last_direction;
}


/* ===================== Public read APIs ===================== */

uint8_t MGC3130_ReadFull(MGC3130_XYZ_t *data)
{
    uint16_t raw_x;
    uint16_t raw_y;
    uint16_t raw_z;
    uint8_t raw_status;
    uint8_t fresh;

    if (data == 0)
    {
        return MGC3130_ERROR;
    }

    fresh = 0;

    raw_status = MGC3130_ReadOnceRaw(&raw_x, &raw_y, &raw_z);

    if (raw_status == MGC3130_OK)
    {
        if (MGC3130_AcceptCoordinate(raw_x, raw_y, raw_z) == MGC3130_OK)
        {
            fresh = 1;
        }
    }
    else if (raw_status == MGC3130_ERROR)
    {
        MGC3130_UpdateInputState(0);

        if (mgc_have_xyz == 0)
        {
            return MGC3130_ERROR;
        }
    }

    MGC3130_UpdateInputState(fresh);

    if (fresh == 0)
    {
        mgc_ctrl_fresh = 0;

        if (mgc_have_xyz != 0)
        {
            mgc_ctrl_hold_flag = 1;
            MGC3130_UpdateControlLayer();
        }
    }

    MGC3130_StrokeProcess();

    if (mgc_have_xyz == 0)
    {
        data->valid = 0;
        data->fresh = 0;
        data->x = 0;
        data->y = 0;
        data->z = 0;
        data->raw_x = mgc_raw_x_watch;
        data->raw_y = mgc_raw_y_watch;
        data->raw_z = mgc_raw_z_watch;
        data->smooth_x = 0;
        data->smooth_y = 0;
        data->smooth_z = 0;
        data->dx = 0;
        data->dy = 0;
        data->dz = 0;
        data->direction = MGC3130_DIR_NONE;
        data->in_zone = 0;
        data->note_valid = 0;
        data->note_index = 0;
        data->note_freq = 0;
        data->input_active = mgc_input_active;
        data->input_event = mgc_input_event;
        data->input_lost_ms = mgc_input_lost_ms;
        data->block_id = mgc_block_id;
        data->block_x_index = mgc_block_x_index;
        data->block_y_index = mgc_block_y_index;
        data->block_direction = (MGC3130_Direction_t)mgc_block_direction;
        data->block_from_id = mgc_block_from_id;
        data->block_to_id = mgc_block_to_id;
        data->work_mode = mgc_work_mode;
        data->work_mode_changed = mgc_work_mode_changed_flag;
        data->work_dx = mgc_work_dx;
        data->work_dy = mgc_work_dy;

        return MGC3130_NO_DATA;
    }

    data->valid = 1;
    data->fresh = fresh;

    data->x = mgc_last_x;
    data->y = mgc_last_y;
    data->z = mgc_last_z;

    data->raw_x = mgc_raw_x_watch;
    data->raw_y = mgc_raw_y_watch;
    data->raw_z = mgc_raw_z_watch;

    data->smooth_x = mgc_last_x;
    data->smooth_y = mgc_last_y;
    data->smooth_z = mgc_last_z;

    data->dx = (int16_t)((int32_t)mgc_last_x - (int32_t)mgc_prev_x);
    data->dy = (int16_t)((int32_t)mgc_last_y - (int32_t)mgc_prev_y);
    data->dz = (int16_t)((int32_t)mgc_last_z - (int32_t)mgc_prev_z);

    data->direction = mgc_last_direction;

    data->in_zone = mgc_ctrl_in_zone;

    data->note_valid = mgc_note_valid;
    data->note_index = mgc_note_index;
    data->note_freq = mgc_note_freq;

    data->input_active = mgc_input_active;
    data->input_event = mgc_input_event;
    data->input_lost_ms = mgc_input_lost_ms;

    data->block_id = mgc_block_id;
    data->block_x_index = mgc_block_x_index;
    data->block_y_index = mgc_block_y_index;
    data->block_direction = (MGC3130_Direction_t)mgc_block_direction;
    data->block_from_id = mgc_block_from_id;
    data->block_to_id = mgc_block_to_id;

    data->work_mode = mgc_work_mode;
    data->work_mode_changed = mgc_work_mode_changed_flag;
    data->work_dx = mgc_work_dx;
    data->work_dy = mgc_work_dy;

    return MGC3130_OK;
}

uint8_t MGC3130_ReadXYZ(uint16_t *x, uint16_t *y, uint16_t *z)
{
    MGC3130_XYZ_t data;
    uint8_t ret;

    ret = MGC3130_ReadFull(&data);

    if (ret == MGC3130_OK)
    {
        if (x != 0)
        {
            *x = data.x;
        }

        if (y != 0)
        {
            *y = data.y;
        }

        if (z != 0)
        {
            *z = data.z;
        }
    }

    return ret;
}

uint8_t MGC3130_ReadXYZ_Direction(
    uint16_t *x,
    uint16_t *y,
    uint16_t *z,
    MGC3130_Direction_t *direction
)
{
    MGC3130_XYZ_t data;
    uint8_t ret;

    ret = MGC3130_ReadFull(&data);

    if (ret == MGC3130_OK)
    {
        if (x != 0)
        {
            *x = data.x;
        }

        if (y != 0)
        {
            *y = data.y;
        }

        if (z != 0)
        {
            *z = data.z;
        }

        if (direction != 0)
        {
            *direction = data.direction;
        }
    }

    return ret;
}


/* ===================== Clear flags ===================== */

void MGC3130_ClearNoteChangedFlag(void)
{
    mgc_note_changed_flag = 0;
}

void MGC3130_ClearInputChangedFlag(void)
{
    mgc_input_changed_flag = 0;
    mgc_input_event = MGC3130_INPUT_EVENT_NONE;
}

void MGC3130_ClearBlockChangedFlag(void)
{
    mgc_block_changed_flag = 0;
}

void MGC3130_ClearWorkModeChangedFlag(void)
{
    mgc_work_mode_changed_flag = 0;
}


/* ===================== Direction name ===================== */

const char *MGC3130_DirectionName(MGC3130_Direction_t dir)
{
    switch (dir)
    {
        case MGC3130_DIR_LEFT:
            return "LEFT";

        case MGC3130_DIR_RIGHT:
            return "RIGHT";

        case MGC3130_DIR_UP:
            return "UP";

        case MGC3130_DIR_DOWN:
            return "DOWN";

        case MGC3130_DIR_NEAR:
            return "NEAR";

        case MGC3130_DIR_FAR:
            return "FAR";

        case MGC3130_DIR_NONE:
        default:
            return "NONE";
    }
}