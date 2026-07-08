#ifndef __MGC3130_H
#define __MGC3130_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

#define MGC3130_OK              0x00
#define MGC3130_ERROR           0x01
#define MGC3130_NO_DATA         0x02

#define MGC3130_INPUT_EVENT_NONE   0x00
#define MGC3130_INPUT_EVENT_ENTER  0x01
#define MGC3130_INPUT_EVENT_LEAVE  0x02

/*
   Stroke work mode / direction code:
   0 = NONE
   1 = UP
   2 = RIGHT
   3 = DOWN
   4 = LEFT
*/
#define MGC3130_WORK_MODE_NONE        0U
#define MGC3130_WORK_MODE_UP          1U
#define MGC3130_WORK_MODE_RIGHT       2U
#define MGC3130_WORK_MODE_DOWN        3U
#define MGC3130_WORK_MODE_LEFT        4U

typedef enum
{
    MGC3130_DIR_NONE = 0,
    MGC3130_DIR_LEFT,
    MGC3130_DIR_RIGHT,
    MGC3130_DIR_UP,
    MGC3130_DIR_DOWN,
    MGC3130_DIR_NEAR,
    MGC3130_DIR_FAR
} MGC3130_Direction_t;

typedef struct
{
    uint8_t valid;
    uint8_t fresh;

    uint16_t x;
    uint16_t y;
    uint16_t z;

    uint16_t raw_x;
    uint16_t raw_y;
    uint16_t raw_z;

    uint16_t smooth_x;
    uint16_t smooth_y;
    uint16_t smooth_z;

    int16_t dx;
    int16_t dy;
    int16_t dz;

    MGC3130_Direction_t direction;

    uint8_t in_zone;

    uint8_t note_valid;
    uint8_t note_index;
    uint32_t note_freq;

    uint8_t input_active;
    uint8_t input_event;
    uint32_t input_lost_ms;

    uint8_t block_id;
    uint8_t block_x_index;
    uint8_t block_y_index;
    MGC3130_Direction_t block_direction;
    uint8_t block_from_id;
    uint8_t block_to_id;

    uint8_t work_mode;
    uint8_t work_mode_changed;
    int32_t work_dx;
    int32_t work_dy;
} MGC3130_XYZ_t;


/* ===================== Watch variables from mgc3130.c ===================== */

extern volatile uint16_t mgc_raw_x_watch;
extern volatile uint16_t mgc_raw_y_watch;
extern volatile uint16_t mgc_raw_z_watch;

extern volatile uint16_t mgc_ctrl_x;
extern volatile uint16_t mgc_ctrl_y;
extern volatile uint16_t mgc_ctrl_z;

extern volatile uint16_t mgc_ctrl_x_limited;
extern volatile uint16_t mgc_ctrl_y_limited;
extern volatile uint16_t mgc_ctrl_z_limited;

extern volatile uint8_t  mgc_ctrl_valid;
extern volatile uint8_t  mgc_ctrl_fresh;
extern volatile uint8_t  mgc_ctrl_in_zone;
extern volatile uint8_t  mgc_ctrl_hold_flag;

extern volatile uint8_t  mgc_note_valid;
extern volatile uint8_t  mgc_note_index;
extern volatile uint8_t  mgc_note_changed_flag;
extern volatile uint32_t mgc_note_freq;
extern volatile uint32_t mgc_note_event_seq;

extern volatile uint8_t  mgc_input_active;
extern volatile uint8_t  mgc_input_changed_flag;
extern volatile uint8_t  mgc_input_event;
extern volatile uint32_t mgc_input_event_seq;
extern volatile uint32_t mgc_input_enter_count;
extern volatile uint32_t mgc_input_leave_count;
extern volatile uint32_t mgc_input_lost_ms;

extern volatile uint8_t  mgc_block_id;
extern volatile uint8_t  mgc_block_x_index;
extern volatile uint8_t  mgc_block_y_index;
extern volatile uint8_t  mgc_block_candidate_watch;
extern volatile uint8_t  mgc_block_changed_flag;
extern volatile uint8_t  mgc_block_from_id;
extern volatile uint8_t  mgc_block_to_id;
extern volatile uint8_t  mgc_block_direction;
extern volatile uint32_t mgc_block_event_seq;
extern volatile uint32_t mgc_block_change_count;

extern volatile uint8_t  mgc_work_mode;
extern volatile uint8_t  mgc_work_mode_changed_flag;
extern volatile uint32_t mgc_work_mode_event_seq;
extern volatile uint32_t mgc_work_mode_change_count;
extern volatile int32_t  mgc_work_dx;
extern volatile int32_t  mgc_work_dy;
extern volatile uint16_t mgc_work_from_x;
extern volatile uint16_t mgc_work_from_y;
extern volatile uint16_t mgc_work_to_x;
extern volatile uint16_t mgc_work_to_y;

extern volatile uint8_t  mgc_dbg_head3;
extern volatile uint8_t  mgc_dbg_head4;
extern volatile uint8_t  mgc_dbg_read_status;

extern volatile uint32_t mgc_dbg_valid_count;
extern volatile uint32_t mgc_dbg_status_count;
extern volatile uint32_t mgc_dbg_no_ts_count;
extern volatile uint32_t mgc_dbg_other_count;
extern volatile uint32_t mgc_dbg_zero_reject_count;
extern volatile uint32_t mgc_dbg_jump_reject_count;
extern volatile uint32_t mgc_dbg_z_reject_count;

extern volatile uint8_t  mgc_ts_before_read;
extern volatile uint8_t  mgc_ts_after_read;
extern volatile uint8_t  mgc_ts_after_force_high;
extern volatile uint32_t mgc_ts_low_count;
extern volatile uint32_t mgc_ts_high_count;

extern volatile uint8_t  mgc_cfg_enable_output_status;
extern volatile uint8_t  mgc_cfg_lock_output_status;
extern volatile uint8_t  mgc_cfg_enable_gesture_status;

extern volatile uint8_t  mgc_ack_read_status;
extern volatile uint8_t  mgc_ack_type;
extern volatile uint16_t mgc_ack_error_code;




/* ===================== Stroke-level gesture recognizer ===================== */

#define MGC_STROKE_STATE_IDLE           0U
#define MGC_STROKE_STATE_ARMED          1U
#define MGC_STROKE_STATE_MOTION_SETTLE  2U
#define MGC_STROKE_STATE_TRACKING       3U
#define MGC_STROKE_STATE_LOCKED         4U

extern volatile uint8_t  mgc_stroke_state;

extern volatile uint16_t mgc_stroke_start_x;
extern volatile uint16_t mgc_stroke_start_y;
extern volatile uint16_t mgc_stroke_current_x;
extern volatile uint16_t mgc_stroke_current_y;

extern volatile uint32_t mgc_stroke_start_x_norm;
extern volatile uint32_t mgc_stroke_start_y_norm;
extern volatile uint32_t mgc_stroke_current_x_norm;
extern volatile uint32_t mgc_stroke_current_y_norm;

extern volatile int32_t  mgc_stroke_dx;
extern volatile int32_t  mgc_stroke_dy;

extern volatile uint32_t mgc_stroke_abs_dx;
extern volatile uint32_t mgc_stroke_abs_dy;
extern volatile uint32_t mgc_stroke_major_delta;
extern volatile uint32_t mgc_stroke_minor_delta;
extern volatile uint32_t mgc_stroke_speed_per_sec;

extern volatile uint16_t mgc_stroke_confidence_permil;

extern volatile uint8_t  mgc_stroke_candidate_dir;
extern volatile uint8_t  mgc_stroke_last_dir;
extern volatile uint8_t  mgc_stroke_note;
extern volatile uint8_t  mgc_stroke_velocity;
extern volatile uint8_t  mgc_stroke_changed_flag;

extern volatile uint32_t mgc_stroke_event_seq;
extern volatile uint32_t mgc_stroke_fire_count;
extern volatile uint32_t mgc_stroke_rearm_count;
extern volatile uint32_t mgc_stroke_reset_count;
extern volatile uint32_t mgc_stroke_low_confidence_count;
extern volatile uint32_t mgc_stroke_low_speed_count;
extern volatile uint32_t mgc_stroke_same_continue_suppress_count;
extern volatile uint32_t mgc_stroke_interval_suppress_count;
extern volatile uint32_t mgc_stroke_axis_reject_count;
extern volatile uint32_t mgc_stroke_enter_wait_ms;
extern volatile uint32_t mgc_stroke_min_duration_reject_count;
extern volatile uint32_t mgc_stroke_arm_start_reject_count;
extern volatile uint32_t mgc_stroke_lock_hold_wait_count;
extern volatile uint32_t mgc_stroke_motion_settle_sample;
extern volatile uint32_t mgc_stroke_motion_settle_count;
extern volatile uint32_t mgc_stroke_reacquire_jump_count;
extern volatile uint32_t mgc_stroke_opposite_fire_count;
extern volatile uint32_t mgc_stroke_opposite_reject_count;


void MGC3130_StrokeReset(void);
void MGC3130_StrokeProcess(void);
void MGC3130_ClearStrokeChangedFlag(void);

/* ===================== Public APIs ===================== */

uint8_t MGC3130_Init(void);

uint8_t MGC3130_ReadFull(MGC3130_XYZ_t *data);
uint8_t MGC3130_ReadXYZ(uint16_t *x, uint16_t *y, uint16_t *z);
uint8_t MGC3130_ReadXYZ_Direction(
    uint16_t *x,
    uint16_t *y,
    uint16_t *z,
    MGC3130_Direction_t *direction
);

void MGC3130_ClearNoteChangedFlag(void);
void MGC3130_ClearInputChangedFlag(void);
void MGC3130_ClearBlockChangedFlag(void);
void MGC3130_ClearWorkModeChangedFlag(void);

const char *MGC3130_DirectionName(MGC3130_Direction_t dir);

#ifdef __cplusplus
}
#endif

#endif