#ifndef __LIGHT_RGB_H__
#define __LIGHT_RGB_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

#define LIGHT_RGB_LED_COUNT             14U
#define LIGHT_RGB_DEFAULT_BRIGHTNESS    220U

#define LIGHT_RGB_GAME_STATE_READY      0U
#define LIGHT_RGB_GAME_STATE_FLYING     1U
#define LIGHT_RGB_GAME_STATE_JUDGE      2U
#define LIGHT_RGB_GAME_STATE_RESULT     3U

#define LIGHT_RGB_GAME_RESULT_NONE      0U
#define LIGHT_RGB_GAME_RESULT_PERFECT   1U
#define LIGHT_RGB_GAME_RESULT_GOOD      2U
#define LIGHT_RGB_GAME_RESULT_MISS      3U
#define LIGHT_RGB_GAME_RESULT_WRONG     4U

void LightRGB_Init(void);
void LightRGB_SetBrightness(uint8_t brightness);
uint8_t LightRGB_GetBrightness(void);

/* Fixed strip color mode:
 * physical strip 1..7 each uses one fixed color.
 * Color index: 0=Red, 1=Green, 2=Blue, 3=Yellow, 4=Purple, 5=Cyan, 6=White.
 */
void LightRGB_SetFixedStripColorMode(uint8_t enable);
uint8_t LightRGB_GetFixedStripColorMode(void);
void LightRGB_SetPhysicalColorOrder(uint8_t p1_color,
                                    uint8_t p2_color,
                                    uint8_t p3_color,
                                    uint8_t p4_color,
                                    uint8_t p5_color,
                                    uint8_t p6_color,
                                    uint8_t p7_color);

void LightRGB_Clear(void);
void LightRGB_SetPixel(uint16_t index, uint8_t r, uint8_t g, uint8_t b);
void LightRGB_SetAll(uint8_t r, uint8_t g, uint8_t b);
void LightRGB_SetPortAll(uint8_t port, uint8_t r, uint8_t g, uint8_t b);
HAL_StatusTypeDef LightRGB_Show(void);

void LightRGB_SetAppMode(uint8_t app_mode);
void LightRGB_Mode0SetNoteGroup(uint8_t note_group);
void LightRGB_Mode0Note(uint8_t midi_note, uint8_t velocity);
void LightRGB_Mode1Music(uint8_t midi_note, uint8_t music_index, uint8_t velocity);
void LightRGB_Mode2Game(uint8_t target_dir, uint8_t state, uint8_t result, uint8_t progress, uint8_t combo);
void LightRGB_EffectTask(void);

void LightRGB_TestOnce(void);
void LightRGB_TestTask(void);

extern volatile uint32_t light_rgb_initialized;
extern volatile uint32_t light_rgb_show_count;
extern volatile uint32_t light_rgb_busy_skip_count;

extern volatile uint32_t light_rgb_spi1_show_count;
extern volatile uint32_t light_rgb_spi2_show_count;
extern volatile uint32_t light_rgb_spi1_error_count;
extern volatile uint32_t light_rgb_spi2_error_count;
extern volatile uint32_t light_rgb_spi1_last_hal_status;
extern volatile uint32_t light_rgb_spi2_last_hal_status;

extern volatile uint32_t light_rgb_tim1_show_count;
extern volatile uint32_t light_rgb_tim2_show_count;
extern volatile uint32_t light_rgb_tim3_show_count;
extern volatile uint32_t light_rgb_tim5_show_count;
extern volatile uint32_t light_rgb_tim8_show_count;
extern volatile uint32_t light_rgb_tim_error_count;
extern volatile uint32_t light_rgb_tim_busy_mask;
extern volatile uint32_t light_rgb_tim_last_hal_status;
extern volatile uint32_t light_rgb_tim2_last_hal_status;
extern volatile uint32_t light_rgb_tim5_last_hal_status;

extern volatile uint32_t light_rgb_test_step;
extern volatile uint32_t light_rgb_color_phase;
extern volatile uint8_t  light_rgb_fixed_strip_color_mode;
extern volatile uint8_t  light_rgb_physical_color_order[7];
extern volatile uint8_t  light_rgb_effect_boost_percent;
extern volatile uint8_t  light_rgb_min_effect_scale;  /* keep 0 for high-contrast background */
extern volatile uint8_t  light_rgb_liquid_wave_strength;
extern volatile uint8_t  light_rgb_game_target_contrast;
extern volatile uint8_t  light_rgb_background_breath;
extern volatile uint8_t  light_rgb_flow_highlight_min;
extern volatile uint8_t  light_rgb_flow_white_core;

extern volatile uint8_t  light_rgb_app_mode;
extern volatile uint8_t  light_rgb_active_note;
extern volatile uint8_t  light_rgb_active_lane;
extern volatile uint8_t  light_rgb_active_velocity;
extern volatile uint8_t  light_rgb_active_fill_count;
extern volatile uint8_t  light_rgb_mode0_anim_enable;
extern volatile uint8_t  light_rgb_mode0_anim_phase;
extern volatile uint8_t  light_rgb_mode0_anim_fill_current;
extern volatile uint8_t  light_rgb_mode0_anim_fill_target;
extern volatile uint8_t  light_rgb_mode0_anim_hold_count;
extern volatile uint8_t  light_rgb_mode0_anim_hold_frames;
extern volatile uint8_t  light_rgb_mode0_anim_rise_step;
extern volatile uint8_t  light_rgb_mode0_anim_fall_step;
extern volatile uint8_t  light_rgb_mode0_random_fill_enable;
extern volatile uint8_t  light_rgb_mode0_fill_min;
extern volatile uint8_t  light_rgb_mode0_fill_max;
extern volatile uint8_t  light_rgb_mode0_fill_jitter;
extern volatile uint8_t  light_rgb_mode0_effect_period_ms;
extern volatile uint8_t  light_rgb_mode0_speed_level;      /* random visual speed tag, not gesture speed */
extern volatile uint8_t  light_rgb_mode0_last_fill;
extern volatile uint16_t light_rgb_mode0_note_interval_ms;  /* kept for Watch compatibility; no longer used */
extern volatile uint32_t light_rgb_mode0_last_note_tick;    /* kept for Watch compatibility; no longer used */
extern volatile uint8_t  light_rgb_mode0_rng_seed;
extern volatile uint8_t  light_rgb_anim_start_random_enable;
extern volatile uint8_t  light_rgb_anim_start_fill_min;
extern volatile uint8_t  light_rgb_anim_start_fill_max;
extern volatile uint8_t  light_rgb_anim_last_start_fill;
extern volatile uint8_t  light_rgb_mode1_anim_enable;
extern volatile uint8_t  light_rgb_mode1_anim_phase;
extern volatile uint8_t  light_rgb_mode1_anim_fill_current;
extern volatile uint8_t  light_rgb_mode1_anim_fill_target;
extern volatile uint8_t  light_rgb_mode1_anim_hold_count;
extern volatile uint8_t  light_rgb_mode1_anim_hold_frames;
extern volatile uint8_t  light_rgb_mode1_anim_rise_step;
extern volatile uint8_t  light_rgb_mode1_anim_fall_step;
extern volatile uint8_t  light_rgb_mode1_idle_dark;
extern volatile uint8_t  light_rgb_mode1_background_enable;
extern volatile uint8_t  light_rgb_mode1_background_scale;
extern volatile uint8_t  light_rgb_mode1_background_breath_enable;
extern volatile uint8_t  light_rgb_mode1_background_flow_enable;
extern volatile uint8_t  light_rgb_mode1_background_flow_speed;
extern volatile uint8_t  light_rgb_mode1_background_rainbow_scale;
extern volatile uint8_t  light_rgb_mode1_effect_period_ms;
extern volatile uint8_t  light_rgb_mode1_last_fill;
extern volatile uint8_t  light_rgb_note_group;
extern volatile uint8_t  light_rgb_music_note;
extern volatile uint8_t  light_rgb_music_index;
extern volatile uint32_t light_rgb_mode0_note_count;
extern volatile uint32_t light_rgb_mode1_note_count;
extern volatile uint32_t light_rgb_effect_frame_count;

extern volatile uint8_t  light_rgb_game_target_dir;
extern volatile uint8_t  light_rgb_game_state;
extern volatile uint8_t  light_rgb_game_result;
extern volatile uint8_t  light_rgb_game_progress;
extern volatile uint8_t  light_rgb_game_combo;
extern volatile uint32_t light_rgb_mode2_update_count;

#ifdef __cplusplus
}
#endif

#endif /* __LIGHT_RGB_H__ */