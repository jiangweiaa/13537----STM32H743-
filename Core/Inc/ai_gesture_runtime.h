#ifndef AI_GESTURE_RUNTIME_H
#define AI_GESTURE_RUNTIME_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

/*
 * Runtime wrapper for the trained AI gesture model.
 *
 * It uses the same preprocessed coordinate stream as the training collector:
 *   mgc_ctrl_x / mgc_ctrl_y / mgc_ctrl_z / mgc_ctrl_fresh / mgc_input_active
 *
 * Output policy:
 *   - One hand enter -> slide -> quiet/leave segment produces at most one AI event.
 *   - The AI result is also injected into the existing mgc_stroke_* and
 *     mgc_work_mode_* event variables, so current main.c can keep using
 *     the old note/music handling logic.
 */

#define AI_GESTURE_RUNTIME_ENABLE          1U

/* Direction codes are kept the same as ai_gesture_model.h and MGC3130 work mode. */
#define AI_GESTURE_NONE                    0U
#define AI_GESTURE_UP                      1U
#define AI_GESTURE_RIGHT                   2U
#define AI_GESTURE_DOWN                    3U
#define AI_GESTURE_LEFT                    4U

void AI_GestureRuntime_Init(void);
void AI_GestureRuntime_Task(void);
void AI_GestureRuntime_ClearChangedFlag(void);

/* Watch variables. */
extern volatile uint8_t  ai_rt_state;
extern volatile uint8_t  ai_rt_dir;
extern volatile uint8_t  ai_rt_changed_flag;
extern volatile uint32_t ai_rt_event_seq;
extern volatile uint32_t ai_rt_accept_count;
extern volatile uint32_t ai_rt_drop_count;
extern volatile uint32_t ai_rt_low_confidence_count;
extern volatile uint16_t ai_rt_confidence_permil;

extern volatile int32_t  ai_rt_dx;
extern volatile int32_t  ai_rt_dy;
extern volatile uint32_t ai_rt_abs_dx;
extern volatile uint32_t ai_rt_abs_dy;
extern volatile uint32_t ai_rt_major;
extern volatile uint32_t ai_rt_minor;
extern volatile uint32_t ai_rt_path;
extern volatile uint32_t ai_rt_duration;
extern volatile uint32_t ai_rt_speed;
extern volatile uint16_t ai_rt_feature_confidence;
extern volatile uint16_t ai_rt_straightness;
extern volatile uint16_t ai_rt_x_start;
extern volatile uint16_t ai_rt_y_start;
extern volatile uint16_t ai_rt_z_start;
extern volatile uint16_t ai_rt_x_end;
extern volatile uint16_t ai_rt_y_end;
extern volatile uint16_t ai_rt_z_end;
extern volatile uint32_t ai_rt_samples;
extern volatile uint32_t ai_rt_motion_steps;

#ifdef __cplusplus
}
#endif

#endif /* AI_GESTURE_RUNTIME_H */
