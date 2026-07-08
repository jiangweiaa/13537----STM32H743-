/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : MGC3130 stroke gesture + M5Stack Unit Synth MIDI output
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "fatfs.h"
#include "i2c.h"
#include "memorymap.h"
#include "sdmmc.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "mgc3130.h"
#include "ai_gesture_runtime.h"
#include "oled_ui.h"
#include "light_RGB.h"
#include "paj7620.h"
#include "app_sd.h"
#include "music_agent.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

typedef struct
{
  GPIO_TypeDef *port;
  uint16_t pin;

  uint8_t raw_pressed;
  uint8_t stable_pressed;
  uint8_t last_stable_pressed;

  uint8_t press_event;
  uint8_t release_event;

  uint32_t last_raw_change_tick;
} App_Button_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define MGC_READ_PERIOD_MS       5U

#define MGC_BOOT_READ_COUNT      10U
#define MGC_BOOT_READ_DELAY_MS   5U

/*
   Unit Synth / MIDI settings.
   USART3 baud rate must be 31250 in CubeMX.
*/
#define SYNTH_MIDI_CHANNEL       0U
#define SYNTH_NOTE_VELOCITY      100U
#define SYNTH_NOTE_DURATION_MS   180U
#define SYNTH_MASTER_VOLUME      90U

#define SYNTH_PROGRAM_PIANO      0U
#define SYNTH_PROGRAM_MUSIC_BOX  10U
#define SYNTH_PROGRAM_GAME_LEAD  80U
/*
   1 = power-on C4 test note
   0 = disable boot test
*/
#define SYNTH_BOOT_TEST_ENABLE   0U

/* ===================== Button mode settings ===================== */

#define APP_BIG_MODE_NOTE        0U
#define APP_BIG_MODE_MUSIC       1U
#define APP_BIG_MODE_GAME        2U
#define APP_BIG_MODE_COUNT       3U

#define APP_NOTE_GROUP_1         1U   /* Do Re Mi Fa */
#define APP_NOTE_GROUP_2         2U   /* Sol La Si High-Do */
#define APP_NOTE_GROUP_COUNT     2U

#define APP_FINGER_MODE_1        2U   /* Keep old vision variable meaning: gesture 2 = group 1 */
#define APP_FINGER_MODE_2        3U   /* Keep old vision variable meaning: gesture 3 = group 2 */

#define BUTTON_TASK_PERIOD_MS    5U
#define BUTTON_DEBOUNCE_MS       30U

/* ===================== PAJ7620 control settings ===================== */

#define APP_PAJ_GESTURE_LOCK_MS       120U
#define APP_PAJ_TASK_PERIOD_IDLE_MS   30U
#define APP_PAJ_TASK_PERIOD_ACTIVE_MS 45U
#define APP_PAJ_DEFER_TIMEOUT_MS      320U
#define APP_PAJ_RECOVER_PERIOD_MS     300U

/*
   PAJ filter is disabled.
   Keep PAJ behavior close to the original driver: every decoded PAJ gesture is
   passed to the mode-switch logic.  The scheduler/defer logic is still kept so
   PAJ will not block an active MGC3130 stroke.
*/
#define APP_PAJ_CENTER_FILTER_ENABLE  0U
#define APP_PAJ_CENTER_FILTER_LEVEL   0U

/*
   PAJ UP/DOWN big-mode switching is back to single-gesture mode.
   One UP/DOWN gesture directly changes the big mode.  The old two-gesture
   confirmation code is kept below but disabled by this switch.
*/
#define APP_PAJ_BIG_MODE_CONFIRM_ENABLE      0U
#define APP_PAJ_BIG_MODE_CONFIRM_WINDOW_MS   4000U
#define APP_PAJ_BIG_MODE_CONFIRM_MIN_GAP_MS  70U
#define APP_PAJ_BIG_MODE_RETURN_IGNORE_MS    900U

#define APP_PAJ_RAW_RIGHT             0x01U
#define APP_PAJ_RAW_LEFT              0x02U
#define APP_PAJ_RAW_UP                0x04U
#define APP_PAJ_RAW_DOWN              0x08U
#define APP_PAJ_RAW_FORWARD           0x10U
#define APP_PAJ_RAW_BACKWARD          0x20U
#define APP_PAJ_RAW_CLOCKWISE         0x40U
#define APP_PAJ_RAW_ANTICLOCKWISE     0x80U
#define APP_PAJ_RAW_CARDINAL_MASK     (APP_PAJ_RAW_RIGHT | APP_PAJ_RAW_LEFT | APP_PAJ_RAW_UP | APP_PAJ_RAW_DOWN)

/* ===================== PAJ octave scale settings ===================== */

#define APP_SCALE_LOW                 (-1)
#define APP_SCALE_MID                 0
#define APP_SCALE_HIGH                1
#define APP_SCALE_MIN                 APP_SCALE_LOW
#define APP_SCALE_MAX                 APP_SCALE_HIGH
#define APP_SCALE_MIDI_STEP           12

#define APP_MUSIC_SELECT_COUNT        9U
#define APP_MUSIC_SD_SONG_MAX          9U
#define APP_MUSIC_SD_PATH_SIZE         32U

/* ===================== Pseudo music mode settings ===================== */

/*
   Mode 1 guided music:
   OLED shows the next required note and direction.
   Only the correct stroke direction plays the note and advances the score.
   Wrong strokes are ignored silently: no sound, no WRONG prompt, no index step.
*/
#define APP_MUSIC_GESTURE_LOCK_MS      70U
/* Fixed non-blocking gap between two accepted notes in mode 1.
   MGC events are still consumed during this gap, but they will not play or
   advance the score. This avoids one fast physical stroke triggering two notes. */
#define APP_MUSIC_NOTE_INTERVAL_MS     330U
#define APP_MUSIC_NOTE_DURATION_MS     260U
#define APP_MUSIC_NOTE_COUNT           96U
#define APP_MUSIC_SOURCE_BUILTIN        0U
#define APP_MUSIC_SOURCE_SD             1U

/* ===================== Mode 2 rhythm game settings ===================== */

#define APP_GAME_READY_MS              1200U
#define APP_GAME_FLY_MS                1700U
#define APP_GAME_JUDGE_CENTER_MS       1450U
#define APP_GAME_PERFECT_WINDOW_MS     220U
#define APP_GAME_GOOD_WINDOW_MS        450U
#define APP_GAME_RESULT_MS             700U
#define APP_GAME_INPUT_LOCK_MS         340U

#define APP_GAME_DIFFICULTY_MIN        1U
#define APP_GAME_DIFFICULTY_MAX        2U
#define APP_GAME_DIFFICULTY_EASY       1U
#define APP_GAME_DIFFICULTY_HARD       2U

#define APP_GAME_FLY_MIN_MS            850U
#define APP_GAME_FLY_MAX_MS            1900U
#define APP_GAME_JUDGE_OFFSET_MS       250U
#define APP_GAME_JUDGE_MIN_MS          620U

#define APP_GAME_EASY_PERFECT_MS       260U
#define APP_GAME_EASY_GOOD_MS          520U
#define APP_GAME_HARD_PERFECT_MS       180U
#define APP_GAME_HARD_GOOD_MS          380U

#define APP_GAME_RELAX_AXIS_MIN        900
#define APP_GAME_RELAX_OTHER_MAX       3600

#define APP_GAME_STATE_READY           0U
#define APP_GAME_STATE_FLYING          1U
#define APP_GAME_STATE_JUDGE           2U
#define APP_GAME_STATE_RESULT          3U

#define APP_GAME_RESULT_NONE           0U
#define APP_GAME_RESULT_PERFECT        1U
#define APP_GAME_RESULT_GOOD           2U
#define APP_GAME_RESULT_MISS           3U
#define APP_GAME_RESULT_WRONG          4U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* ===================== MGC3130 basic watch variables ===================== */

volatile uint16_t mgc_x = 0;
volatile uint16_t mgc_y = 0;
volatile uint16_t mgc_z = 0;

volatile MGC3130_Direction_t mgc_dir = MGC3130_DIR_NONE;
volatile uint8_t mgc_dir_value = 0;

volatile uint8_t mgc_init_status = 0xFF;
volatile uint8_t mgc_read_status = 0xFF;

volatile uint32_t mgc_ok_count = 0;
volatile uint32_t mgc_no_data_count = 0;
volatile uint32_t mgc_error_count = 0;
volatile uint32_t mgc_loop_count = 0;

volatile uint32_t mgc_boot_read_count = 0;

static MGC3130_XYZ_t mgc_data;
static uint32_t last_mgc_tick = 0;


/* ===================== MGC3130 coordinate watch variables ===================== */

volatile uint8_t app_mgc_fresh = 0;
volatile uint8_t app_mgc_in_zone = 0;

volatile uint16_t app_mgc_smooth_x = 0;
volatile uint16_t app_mgc_smooth_y = 0;
volatile uint16_t app_mgc_smooth_z = 0;


/* ===================== MGC3130 note watch variables ===================== */

volatile uint8_t app_note_valid = 0;
volatile uint8_t app_note_index = 0;
volatile uint8_t app_note_changed = 0;
volatile uint32_t app_note_freq = 0;

volatile uint32_t app_note_event_seq_seen = 0;
volatile uint32_t app_note_update_count = 0;


/* ===================== MGC3130 input interval watch variables ===================== */

volatile uint8_t app_mgc_input_active = 0;
volatile uint8_t app_mgc_input_event = 0;
volatile uint8_t app_mgc_input_changed = 0;
volatile uint32_t app_mgc_input_event_seq_seen = 0;
volatile uint32_t app_mgc_input_lost_ms = 0;
volatile uint32_t app_mgc_input_on_count = 0;
volatile uint32_t app_mgc_input_off_count = 0;


/* ===================== MGC3130 9-block watch variables ===================== */

volatile uint8_t app_mgc_block_id = 0;
volatile uint8_t app_mgc_block_x_index = 0;
volatile uint8_t app_mgc_block_y_index = 0;
volatile uint8_t app_mgc_block_candidate = 0;
volatile uint8_t app_mgc_block_changed = 0;
volatile uint8_t app_mgc_block_from_id = 0;
volatile uint8_t app_mgc_block_to_id = 0;
volatile uint8_t app_mgc_block_dir_value = 0;
volatile uint32_t app_mgc_block_event_seq_seen = 0;
volatile uint32_t app_mgc_block_change_count = 0;


/* ===================== MGC3130 4-direction work mode watch variables ===================== */

volatile uint8_t app_mgc_work_mode = 0;
volatile uint8_t app_mgc_work_mode_changed = 0;
volatile uint32_t app_mgc_work_mode_event_seq_seen = 0;
volatile uint32_t app_mgc_work_mode_change_count = 0;
volatile int32_t app_mgc_work_dx = 0;
volatile int32_t app_mgc_work_dy = 0;
volatile uint16_t app_mgc_work_from_x = 0;
volatile uint16_t app_mgc_work_from_y = 0;
volatile uint16_t app_mgc_work_to_x = 0;
volatile uint16_t app_mgc_work_to_y = 0;


/* ===================== MGC3130 stroke watch variables ===================== */

volatile uint32_t app_stroke_event_seq_seen = 0;
volatile uint8_t app_stroke_dir = 0;
volatile uint8_t app_stroke_note = 0;
volatile uint8_t app_stroke_velocity = 0;
volatile uint32_t app_stroke_play_count = 0;

/*
   Old-rule gesture event source used by the synth output layer.
   Sound is triggered by mgc_stroke_event_seq / mgc_stroke_last_dir.
   AI runtime is kept only as an optional Watch/debug source, not as the
   note trigger source in this version.
*/
volatile uint32_t app_rule_note_event_seq_seen = 0;
volatile uint32_t app_rule_music_event_seq_seen = 0;
volatile uint32_t app_rule_note_trigger_count = 0;
volatile uint32_t app_rule_music_trigger_count = 0;

volatile uint32_t app_ai_note_event_seq_seen = 0;
volatile uint32_t app_ai_music_event_seq_seen = 0;
volatile uint8_t app_ai_dir = 0;
volatile uint32_t app_ai_note_trigger_count = 0;
volatile uint32_t app_ai_music_trigger_count = 0;


/* ===================== Unit Synth / MIDI watch variables ===================== */

volatile uint8_t synth_status = 0xFF;
volatile uint8_t synth_note_is_on = 0;
volatile uint8_t synth_current_note = 0;
volatile uint8_t synth_last_note = 0;
volatile uint8_t synth_last_velocity = 0;
volatile uint32_t synth_note_on_count = 0;
volatile uint32_t synth_note_off_count = 0;
volatile uint32_t synth_uart_error_count = 0;
volatile uint32_t synth_note_off_tick = 0;

/* OLED drawing is software-I2C and can occupy the CPU long enough to make
   gesture-to-MIDI feel delayed. After a NoteOn, pause OLED animation briefly;
   audio and MGC sampling have priority over visual smoothness. */
#define APP_OLED_AUDIO_GUARD_MS  85U
volatile uint32_t app_oled_audio_guard_until_tick = 0U;
volatile uint32_t app_oled_audio_skip_count = 0U;

/* ===================== Button / mode watch variables ===================== */

volatile uint8_t app_big_mode = APP_BIG_MODE_NOTE;
volatile uint32_t app_big_mode_switch_count = 0;

volatile uint8_t app_vision_finger_mode = APP_FINGER_MODE_1;
volatile uint8_t app_note_group = APP_NOTE_GROUP_1;
volatile uint8_t app_note_group_old = APP_NOTE_GROUP_1;
volatile uint8_t app_note_group_new = APP_NOTE_GROUP_1;
volatile uint8_t app_note_group_slide_dir = PAJ_GESTURE_NONE;
volatile uint32_t app_note_group_cycle_count = 0U;

/* PAJ7620 gesture-control watch variables.
   UP/DOWN  : switch big mode
   LEFT/RIGHT in mode 0: switch note group
   LEFT/RIGHT in mode 1: switch built-in music variant
   mode 2 left/right: reserved, no action for now */
volatile uint32_t app_paj_event_seq_seen = 0U;
volatile uint8_t app_paj_gesture = 0U;
volatile uint8_t app_paj_old_mode = 0U;
volatile uint8_t app_paj_new_mode = 0U;
volatile uint32_t app_paj_mode_switch_count = 0U;
volatile uint32_t app_paj_note_group_switch_count = 0U;
volatile uint32_t app_paj_music_switch_count = 0U;
volatile uint32_t app_paj_ignore_count = 0U;
volatile uint32_t app_paj_last_accept_tick = 0U;

/* PAJ center-filter watch variables. */
volatile uint8_t  app_paj_filter_enable = APP_PAJ_CENTER_FILTER_ENABLE;
volatile uint8_t  app_paj_raw0_watch = 0U;
volatile uint8_t  app_paj_raw1_watch = 0U;
volatile uint8_t  app_paj_expected_raw0 = 0U;
volatile uint32_t app_paj_edge_reject_count = 0U;
volatile uint32_t app_paj_ambiguous_reject_count = 0U;
volatile uint32_t app_paj_noncardinal_reject_count = 0U;
volatile uint32_t app_paj_soft_accept_count = 0U;
volatile uint8_t  app_paj_filter_level_watch = APP_PAJ_CENTER_FILTER_LEVEL;

/* PAJ/MGC cooperative scheduler watch variables.
   MGC3130 is the real-time instrument input, so it always has higher priority.
   PAJ7620 is polled at a lower fixed rate and big-mode commands are deferred
   while the MGC hand is active. */
volatile uint32_t app_paj_task_count = 0U;
volatile uint32_t app_paj_skip_count = 0U;
volatile uint32_t app_paj_defer_count = 0U;
volatile uint32_t app_paj_defer_apply_count = 0U;
volatile uint8_t  app_paj_pending_valid = 0U;
volatile uint8_t  app_paj_pending_gesture = PAJ_GESTURE_NONE;
volatile uint32_t app_paj_pending_tick = 0U;
volatile uint32_t app_paj_last_task_tick = 0U;
volatile uint8_t  app_paj_runtime_ready = 0U;
volatile uint32_t app_paj_last_i2c_error_count = 0U;

/* PAJ UP/DOWN two-swipe confirmation watch variables. */
volatile uint8_t  app_paj_big_confirm_enable = APP_PAJ_BIG_MODE_CONFIRM_ENABLE;
volatile uint8_t  app_paj_big_confirm_pending = 0U;
volatile uint8_t  app_paj_big_confirm_gesture = PAJ_GESTURE_NONE;
volatile uint8_t  app_paj_big_confirm_target_mode = APP_BIG_MODE_NOTE;
volatile uint32_t app_paj_big_confirm_first_tick = 0U;
volatile uint32_t app_paj_big_confirm_elapsed_ms = 0U;
volatile uint32_t app_paj_big_confirm_first_count = 0U;
volatile uint32_t app_paj_big_confirm_hit_count = 0U;
volatile uint32_t app_paj_big_confirm_timeout_count = 0U;
volatile uint32_t app_paj_big_confirm_too_fast_count = 0U;
volatile uint32_t app_paj_big_confirm_cancel_count = 0U;
volatile uint8_t  app_paj_big_confirm_up_count = 0U;
volatile uint8_t  app_paj_big_confirm_down_count = 0U;
volatile uint32_t app_paj_big_confirm_window_start_tick = 0U;
volatile uint32_t app_paj_big_confirm_last_up_tick = 0U;
volatile uint32_t app_paj_big_confirm_last_down_tick = 0U;
volatile uint8_t  app_paj_big_confirm_winner_gesture = PAJ_GESTURE_NONE;
volatile uint32_t app_paj_big_confirm_return_ignore_count = 0U;
volatile uint32_t app_paj_big_confirm_same_dir_count = 0U;

volatile uint8_t app_music_selected = 0U;
volatile uint8_t app_music_source = APP_MUSIC_SOURCE_BUILTIN;
volatile uint16_t app_music_effective_count = APP_MUSIC_NOTE_COUNT;
volatile uint32_t app_music_sd_load_attempt_count = 0U;
volatile uint32_t app_music_sd_load_ok_count = 0U;
volatile uint32_t app_music_sd_load_fail_count = 0U;
volatile uint8_t  app_music_sd_song_index = 0U;
volatile uint8_t  app_music_sd_song_loaded_index = 0xFFU;
volatile uint32_t app_music_sd_song_switch_count = 0U;
volatile uint32_t app_music_sd_song_switch_fail_count = 0U;
volatile uint32_t app_music_sd_song_missing_count = 0U;
volatile char     app_music_current_path[APP_MUSIC_SD_PATH_SIZE];

/* PAJ clockwise / anticlockwise octave scale watch variables.
   Scale is used only in mode 0 and mode 1. Mode 2 keeps fixed game notes.
   -1 = LOW octave, 0 = MID/original, +1 = HIGH octave. */
volatile int8_t  app_scale_level = APP_SCALE_MID;
volatile int8_t  app_scale_recommended_level = APP_SCALE_MID;
volatile int8_t  app_scale_octave_shift = 0;
volatile uint8_t app_scale_last_gesture = PAJ_GESTURE_NONE;
volatile uint32_t app_scale_change_count = 0U;
volatile uint32_t app_scale_limit_hit_count = 0U;
volatile uint32_t app_scale_ignore_by_mode_count = 0U;

/* Fallback recommendation for built-in music or old SD files without RECSCALE/RECOCT.
   New SD songs should put RECSCALE=LOW/MID/HIGH in the .ams header. */
static const int8_t app_music_recommended_scale_table[APP_MUSIC_SELECT_COUNT] =
{
  APP_SCALE_MID,  /* song01 / built-in default */
  APP_SCALE_MID,  /* song02 */
  APP_SCALE_MID,  /* song03 */
  APP_SCALE_MID,  /* song04 */
  APP_SCALE_MID,  /* song05 */
  APP_SCALE_MID,  /* song06 */
  APP_SCALE_MID,  /* song07 */
  APP_SCALE_MID,  /* song08 */
  APP_SCALE_MID   /* song09 */
};

/* Button direct-note demo variables.
   KEY1 short press cycles Do/Re/Mi/Fa.
   KEY2 short press cycles Sol/La/Si/High-Do. */
volatile uint8_t app_key1_note_step = 0;
volatile uint8_t app_key2_note_step = 0;
volatile uint8_t app_button_note = 0;
volatile uint32_t app_button_note_play_count = 0;
volatile uint32_t app_button_note_ignored_by_mode_count = 0;

volatile uint8_t app_mapped_note = 0;
volatile uint8_t app_mapped_velocity = 0;
volatile uint32_t app_stroke_ignored_by_mode_count = 0;
volatile uint32_t app_stroke_no_note_count = 0;

volatile uint8_t key0_pressed = 0;
volatile uint8_t key1_pressed = 0;
volatile uint8_t key2_pressed = 0;

volatile uint8_t key0_press_event = 0;
volatile uint8_t key1_press_event = 0;
volatile uint8_t key2_press_event = 0;

volatile uint32_t key0_press_count = 0;
volatile uint32_t key1_press_count = 0;
volatile uint32_t key2_press_count = 0;

/* ===================== Mode 2 rhythm game watch variables ===================== */

volatile uint32_t app_game_score = 0;
volatile uint16_t app_game_combo = 0;
volatile uint16_t app_game_best_combo = 0;
volatile uint8_t app_game_state = APP_GAME_STATE_READY;
volatile uint8_t app_game_target_dir = MGC3130_WORK_MODE_RIGHT;
volatile uint8_t app_game_target_note = 60U;
volatile uint8_t app_game_result = APP_GAME_RESULT_NONE;
volatile uint8_t app_game_progress = 0;
volatile uint16_t app_game_note_index = 0;
volatile uint8_t app_game_last_input_dir = 0;
volatile uint32_t app_game_spawn_tick = 0;
volatile uint32_t app_game_judge_tick = 0;
volatile uint32_t app_game_result_tick = 0;
volatile uint32_t app_game_last_input_tick = 0;
volatile uint32_t app_game_stroke_event_seq_seen = 0;
volatile uint32_t app_game_work_event_seq_seen = 0;
volatile uint32_t app_game_perfect_count = 0;
volatile uint32_t app_game_good_count = 0;
volatile uint32_t app_game_miss_count = 0;
volatile uint32_t app_game_wrong_count = 0;
volatile uint32_t app_game_spawn_count = 0;
volatile uint32_t app_game_hit_count = 0;
volatile uint8_t  app_game_source = APP_MUSIC_SOURCE_BUILTIN;
volatile uint8_t  app_game_difficulty = APP_GAME_DIFFICULTY_EASY;
volatile uint16_t app_game_effective_count = APP_MUSIC_NOTE_COUNT;
volatile uint16_t app_game_target_duration_ms = APP_MUSIC_NOTE_DURATION_MS;
volatile uint8_t  app_game_target_velocity = SYNTH_NOTE_VELOCITY;
volatile uint32_t app_game_current_fly_ms = APP_GAME_FLY_MS;
volatile uint32_t app_game_current_judge_center_ms = APP_GAME_JUDGE_CENTER_MS;
volatile uint32_t app_game_current_perfect_window_ms = APP_GAME_PERFECT_WINDOW_MS;
volatile uint32_t app_game_current_good_window_ms = APP_GAME_GOOD_WINDOW_MS;
volatile uint32_t app_game_work_fallback_count = 0;
volatile uint32_t app_game_relaxed_accept_count = 0;
volatile uint32_t app_game_difficulty_change_count = 0;
volatile uint32_t app_game_song_switch_count = 0;

/*
   Physical key mapping is fixed here and does not depend on CubeMX label names.
   KEY0 = PH3 : cycle big mode
   KEY1 = PH2 : select/play Do Re Mi Fa group
   KEY2 = PC13: select/play Sol La Si High-Do group
*/
#define APP_KEY0_GPIO_Port    GPIOH
#define APP_KEY0_Pin          GPIO_PIN_3
#define APP_KEY1_GPIO_Port    GPIOH
#define APP_KEY1_Pin          GPIO_PIN_2
#define APP_KEY2_GPIO_Port    GPIOC
#define APP_KEY2_Pin          GPIO_PIN_13

static App_Button_t key0_button = {APP_KEY0_GPIO_Port, APP_KEY0_Pin, 0, 0, 0, 0, 0, 0U};
static App_Button_t key1_button = {APP_KEY1_GPIO_Port, APP_KEY1_Pin, 0, 0, 0, 0, 0, 0U};
static App_Button_t key2_button = {APP_KEY2_GPIO_Port, APP_KEY2_Pin, 0, 0, 0, 0, 0, 0U};

static uint32_t last_button_tick = 0;


/* ===================== Mode 1 pseudo music watch variables ===================== */

volatile uint8_t app_music_note_index = 0;
volatile uint8_t app_music_current_note = 0;
volatile uint8_t app_music_last_dir = 0;

volatile uint32_t app_music_play_count = 0;
volatile uint32_t app_music_loop_count = 0;
volatile uint32_t app_music_fast_ignore_count = 0;
volatile uint32_t app_music_gesture_count = 0;
volatile uint32_t app_music_work_event_seq_seen = 0;
volatile uint32_t app_music_stroke_event_seq_seen = 0;
volatile uint32_t app_music_last_accept_tick = 0;
volatile uint32_t app_music_next_allowed_tick = 0;
volatile uint32_t app_music_interval_ignore_count = 0;

/* Mode 1 guided prompt watch variables.
   expected_note / expected_dir are the OLED prompt and the only accepted input. */
volatile uint8_t app_music_expected_note = 0;
volatile uint8_t app_music_expected_dir = 0;
volatile uint8_t app_music_last_played_note = 0;
volatile uint32_t app_music_correct_count = 0;
volatile uint32_t app_music_wrong_count = 0;
volatile uint32_t app_music_prompt_update_count = 0;
volatile uint32_t app_music_unsupported_note_count = 0;

/* Mode 1 sensitivity helper: if the stricter stroke event is missed,
   use the older work-mode event as a fallback command. */
volatile uint32_t app_music_work_fallback_count = 0;
volatile uint32_t app_music_stroke_source_count = 0;

static const uint8_t app_music_score[APP_MUSIC_NOTE_COUNT] =
{
  /*
     Dango-style complete music-box melody for gesture note-by-note mode.
     MIDI:
       C4=60, D4=62, E4=64, F4=65, G4=67, A4=69, B4=71,
       C5=72, D5=74.
  */

  64U, 67U, 69U, 67U, 64U, 62U, 60U, 62U,
  64U, 67U, 72U, 69U, 67U, 64U, 62U, 60U,

  60U, 62U, 64U, 67U, 64U, 62U, 60U, 62U,
  64U, 67U, 69U, 72U, 69U, 67U, 64U, 62U,

  67U, 69U, 72U, 74U, 72U, 69U, 67U, 64U,
  65U, 67U, 69U, 67U, 65U, 64U, 62U, 60U,

  64U, 65U, 67U, 69U, 72U, 69U, 67U, 65U,
  64U, 62U, 64U, 67U, 69U, 67U, 64U, 62U,

  60U, 64U, 67U, 72U, 71U, 69U, 67U, 64U,
  62U, 64U, 67U, 69U, 67U, 64U, 62U, 60U,

  64U, 67U, 69U, 67U, 64U, 62U, 60U, 62U,
  64U, 67U, 72U, 69U, 67U, 64U, 62U, 60U
};

static const uint8_t app_game_chart[] =
{
  /* Mode 2 uses Do/Re/Mi/Fa prompts.
     Gesture mapping is kept exactly the same as mode 0 group 1:
       Do = RIGHT, Re = LEFT, Mi = UP, Fa = DOWN. */
  MGC3130_WORK_MODE_RIGHT, MGC3130_WORK_MODE_LEFT,  MGC3130_WORK_MODE_UP,    MGC3130_WORK_MODE_DOWN,
  MGC3130_WORK_MODE_RIGHT, MGC3130_WORK_MODE_RIGHT, MGC3130_WORK_MODE_LEFT,  MGC3130_WORK_MODE_UP,
  MGC3130_WORK_MODE_DOWN,  MGC3130_WORK_MODE_LEFT,  MGC3130_WORK_MODE_UP,    MGC3130_WORK_MODE_RIGHT,
  MGC3130_WORK_MODE_LEFT,  MGC3130_WORK_MODE_DOWN,  MGC3130_WORK_MODE_RIGHT, MGC3130_WORK_MODE_UP,
  MGC3130_WORK_MODE_DOWN,  MGC3130_WORK_MODE_DOWN,  MGC3130_WORK_MODE_LEFT,  MGC3130_WORK_MODE_RIGHT,
  MGC3130_WORK_MODE_UP,    MGC3130_WORK_MODE_LEFT,  MGC3130_WORK_MODE_RIGHT, MGC3130_WORK_MODE_DOWN
};

#define APP_GAME_CHART_COUNT ((uint8_t)(sizeof(app_game_chart) / sizeof(app_game_chart[0])))

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
/* USER CODE BEGIN PFP */

static void MGC3130_Task(void);
static void MGC3130_BootWarmup(void);

static void App_UpdateNoteFromMGC(void);
static void App_UpdateInputFromMGC(void);
static void App_UpdateBlockFromMGC(void);
static void App_UpdateWorkModeFromMGC(void);
static void App_UpdateStrokeFromMGC(void);
static void App_HandleStrokeToSynth(void);
static void App_HandleMusicGesture(void);
static void App_MusicReset(void);
static uint8_t App_MusicNoteToDir(uint8_t note);
static uint8_t App_MusicPeekNote(uint8_t offset);
static uint8_t App_MusicPeekDir(uint8_t offset);
static void App_MusicRefreshPrompt(void);
static void App_MusicPlayExpected(uint8_t dir);
static void App_PlayGameStartMusic(void);
static void App_GameReset(void);
static void App_GameTask(void);
static void App_GameSpawnNext(void);
static void App_GameFinish(uint8_t result);
static void App_GameHandleGesture(uint8_t dir);
static uint8_t App_GameDirToNote(uint8_t dir);
static uint8_t App_GameNoteToDir(uint8_t note);
static uint16_t App_GameGetCount(void);
static uint8_t App_GameGetRawNoteAt(uint16_t index);
static uint16_t App_GameGetDurationAt(uint16_t index);
static uint8_t App_GameGetVelocityAt(uint16_t index);
static void App_GameRefreshSource(void);
static void App_GameSetTimingFromDuration(uint16_t duration_ms);
static void App_GameUpdateOledInfo(void);
static void App_GameAdjustDifficultyByPAJ(uint8_t gesture);
static uint8_t App_GameSwitchSongByPAJ(uint8_t gesture);
static uint8_t App_GameRelaxedDirMatch(uint8_t target_dir);
static int32_t App_Abs32(int32_t v);

static void MIDI_Send2(uint8_t b0, uint8_t b1);
static void MIDI_Send3(uint8_t b0, uint8_t b1, uint8_t b2);
static void MIDI_NoteOn(uint8_t channel, uint8_t note, uint8_t velocity);
static void MIDI_NoteOff(uint8_t channel, uint8_t note);
static void MIDI_SetInstrument(uint8_t channel, uint8_t program);
static void MIDI_AllNotesOff(uint8_t channel);
static void MIDI_ControlChange(uint8_t controller, uint8_t value);
static void MIDI_SetChannelVolume(uint8_t volume);

static void Synth_BootTest(void);
static void Synth_PlayNoteTimed(uint8_t note, uint8_t velocity);
static void Synth_PlayNoteTimedEx(uint8_t note, uint8_t velocity, uint32_t duration_ms);
static void Synth_StopCurrentNote(void);
static void Synth_Task(void);

static void Button_Task(void);
static void Button_UpdateOne(App_Button_t *button, uint32_t now_tick);
static uint8_t Button_ReadPressed(GPIO_TypeDef *port, uint16_t pin);
static void App_ApplyBigModeCore(uint8_t new_mode);
static void App_CycleBigMode(void);
static void App_SetNoteGroup(uint8_t group);
static uint8_t App_NoteGroupToIndex(uint8_t group);
static uint8_t App_IndexToNoteGroup(uint8_t index);
static void App_CycleNoteGroupByPAJ(uint8_t gesture);
static void App_SelectMusic(uint8_t music_id);
static void App_MusicUpdateOledTitle(void);
static void App_MusicBuildPath(uint8_t song_index, char *path, uint8_t size);
static uint8_t App_MusicTryLoadSongIndex(uint8_t song_index);
static uint8_t App_MusicLoadFirstAvailableSD(void);
static uint8_t App_MusicSwitchSDSongByPAJ(uint8_t gesture);
static uint8_t App_MusicTransformNote(uint8_t note);
static uint16_t App_MusicGetCount(void);
static uint8_t App_MusicGetRawNoteAt(uint16_t index);
static uint16_t App_MusicGetDurationAt(uint16_t index);
static uint8_t App_MusicGetVelocityAt(uint16_t index);
static void App_MusicLoadFromSD(void);
static uint8_t App_PAJExpectedRaw0(uint8_t gesture);
static uint8_t App_PAJGestureIsCenterClean(uint8_t gesture);
static void App_PAJScheduledTask(void);
static void App_HandlePAJGesture(void);
static void App_ExecutePAJGesture(uint8_t gesture, uint32_t now_tick);
static void App_QueuePAJGesture(uint8_t gesture, uint32_t now_tick);
static void App_ProcessPendingPAJ(void);
static uint8_t App_MGCIsBusyForPAJ(void);
static uint8_t App_PAJCalcBigModeTarget(uint8_t gesture);
static void App_PAJBigModeConfirmReset(void);
static void App_PAJBigModeConfirmCancel(void);
static uint8_t App_PAJBigModeConfirmPassed(uint8_t gesture, uint8_t target_mode, uint32_t now_tick);
static uint8_t App_MapStrokeDirToNote(uint8_t dir);
static uint8_t App_AudioPriorityActive(void);
static int8_t App_ScaleClampLevel(int8_t level);
static uint8_t App_ApplyScaleToNote(uint8_t note);
static int8_t App_MusicGetRecommendedScaleLevel(uint8_t music_id);
static void App_UpdateRecommendedScale(void);
static void App_UpdateScaleOled(void);
static void App_SetScaleLevel(int8_t level);
static void App_AdjustScaleByPAJ(uint8_t gesture);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* ===================== MIDI / Unit Synth ===================== */

static void MIDI_Send3(uint8_t b0, uint8_t b1, uint8_t b2)
{
  uint8_t data[3];
  HAL_StatusTypeDef ret;

  data[0] = b0;
  data[1] = b1;
  data[2] = b2;

  ret = HAL_UART_Transmit(&huart3, data, 3, 10);

  if (ret == HAL_OK)
  {
    synth_status = 0;
  }
  else
  {
    synth_status = 1;
    synth_uart_error_count++;
  }
}


static void MIDI_Send2(uint8_t b0, uint8_t b1)
{
  uint8_t data[2];
  HAL_StatusTypeDef ret;

  data[0] = b0;
  data[1] = b1;

  ret = HAL_UART_Transmit(&huart3, data, 2, 10);

  if (ret == HAL_OK)
  {
    synth_status = 0;
  }
  else
  {
    synth_status = 1;
    synth_uart_error_count++;
  }
}


static void MIDI_NoteOn(uint8_t channel, uint8_t note, uint8_t velocity)
{
  MIDI_Send3((uint8_t)(0x90 | (channel & 0x0F)), note, velocity);
}


static void MIDI_NoteOff(uint8_t channel, uint8_t note)
{
  MIDI_Send3((uint8_t)(0x80 | (channel & 0x0F)), note, 0);
}


static void MIDI_SetInstrument(uint8_t channel, uint8_t program)
{
  MIDI_Send2((uint8_t)(0xC0 | (channel & 0x0F)), program);
}


static void MIDI_AllNotesOff(uint8_t channel)
{
  MIDI_Send3((uint8_t)(0xB0 | (channel & 0x0F)), 123, 0);
}


static void MIDI_ControlChange(uint8_t controller, uint8_t value)
{
  if (value > 127U)
  {
    value = 127U;
  }

  MIDI_Send3((uint8_t)(0xB0 | (SYNTH_MIDI_CHANNEL & 0x0F)),
             controller,
             value);
}


static void MIDI_SetChannelVolume(uint8_t volume)
{
  MIDI_ControlChange(7U, volume);
}


static void Synth_StopCurrentNote(void)
{
  if (synth_note_is_on != 0U)
  {
    MIDI_NoteOff(SYNTH_MIDI_CHANNEL, synth_current_note);
    synth_note_is_on = 0U;
    synth_note_off_count++;
  }
}


static void Synth_PlayNoteTimedEx(uint8_t note, uint8_t velocity, uint32_t duration_ms)
{
  if (note == 0)
  {
    return;
  }

  if (velocity < 20U)
  {
    velocity = 20U;
  }

  if (velocity > 127U)
  {
    velocity = 127U;
  }

  if (synth_note_is_on != 0)
  {
    MIDI_NoteOff(SYNTH_MIDI_CHANNEL, synth_current_note);
    synth_note_off_count++;
    synth_note_is_on = 0;
  }

  synth_current_note = note;
  synth_last_note = note;
  synth_last_velocity = velocity;

  MIDI_NoteOn(SYNTH_MIDI_CHANNEL, note, velocity);

  synth_note_is_on = 1;
  synth_note_on_count++;
  app_oled_audio_guard_until_tick = HAL_GetTick() + APP_OLED_AUDIO_GUARD_MS;
  synth_note_off_tick = HAL_GetTick() + duration_ms;
}


static void Synth_PlayNoteTimed(uint8_t note, uint8_t velocity)
{
  Synth_PlayNoteTimedEx(note, velocity, SYNTH_NOTE_DURATION_MS);
}


static void Synth_Task(void)
{
  if (synth_note_is_on != 0)
  {
    if ((int32_t)(HAL_GetTick() - synth_note_off_tick) >= 0)
    {
      MIDI_NoteOff(SYNTH_MIDI_CHANNEL, synth_current_note);

      synth_note_is_on = 0;
      synth_note_off_count++;
    }
  }
}

static uint8_t App_AudioPriorityActive(void)
{
  if ((int32_t)(HAL_GetTick() - app_oled_audio_guard_until_tick) < 0)
  {
    return 1U;
  }

  return 0U;
}


/* ===================== PAJ octave scale control ===================== */

static int8_t App_ScaleClampLevel(int8_t level)
{
  if (level < APP_SCALE_MIN)
  {
    return APP_SCALE_MIN;
  }

  if (level > APP_SCALE_MAX)
  {
    return APP_SCALE_MAX;
  }

  return level;
}


static uint8_t App_ApplyScaleToNote(uint8_t note)
{
  int16_t scaled;

  if (note == 0U)
  {
    return 0U;
  }

  scaled = (int16_t)note + ((int16_t)app_scale_level * (int16_t)APP_SCALE_MIDI_STEP);

  if (scaled < 0)
  {
    scaled = 0;
  }
  else if (scaled > 127)
  {
    scaled = 127;
  }

  return (uint8_t)scaled;
}


static int8_t App_MusicGetRecommendedScaleLevel(uint8_t music_id)
{
  if ((app_music_source == APP_MUSIC_SOURCE_SD) && (MusicAgent_IsLoaded() != 0U))
  {
    return App_ScaleClampLevel(MusicAgent_GetRecommendedScaleLevel());
  }

  if (music_id >= APP_MUSIC_SELECT_COUNT)
  {
    music_id = 0U;
  }

  return App_ScaleClampLevel(app_music_recommended_scale_table[music_id]);
}


static void App_UpdateScaleOled(void)
{
  app_scale_octave_shift = (int8_t)(app_scale_level * APP_SCALE_MIDI_STEP);
  OLED_UI_SetScaleInfo(app_scale_level, app_scale_recommended_level);
}


static void App_UpdateRecommendedScale(void)
{
  app_scale_recommended_level = App_MusicGetRecommendedScaleLevel(app_music_selected);
  App_UpdateScaleOled();
}


static void App_SetScaleLevel(int8_t level)
{
  int8_t clamped;

  clamped = App_ScaleClampLevel(level);
  if (clamped == app_scale_level)
  {
    app_scale_limit_hit_count++;
    App_UpdateScaleOled();
    return;
  }

  app_scale_level = clamped;
  app_scale_change_count++;
  App_UpdateScaleOled();
}


static void App_AdjustScaleByPAJ(uint8_t gesture)
{
  app_scale_last_gesture = gesture;

  if (gesture == PAJ_GESTURE_CLOCKWISE)
  {
    App_SetScaleLevel((int8_t)(app_scale_level + 1));
  }
  else if (gesture == PAJ_GESTURE_ANTICLOCKWISE)
  {
    App_SetScaleLevel((int8_t)(app_scale_level - 1));
  }
}


static void Synth_BootTest(void)
{
#if (SYNTH_BOOT_TEST_ENABLE != 0U)
  HAL_Delay(500);

  MIDI_AllNotesOff(SYNTH_MIDI_CHANNEL);
  HAL_Delay(20);

  MIDI_SetInstrument(SYNTH_MIDI_CHANNEL, SYNTH_PROGRAM_PIANO);
  HAL_Delay(20);

  MIDI_NoteOn(SYNTH_MIDI_CHANNEL, 60, SYNTH_NOTE_VELOCITY);
  HAL_Delay(500);
  MIDI_NoteOff(SYNTH_MIDI_CHANNEL, 60);

  synth_last_note = 60;
  synth_last_velocity = SYNTH_NOTE_VELOCITY;
  synth_note_on_count++;
  synth_note_off_count++;
  synth_note_is_on = 0;
#endif
}


/* ===================== Mode 1 pseudo music ===================== */

static void App_MusicReset(void)
{
  app_music_note_index = 0U;
  app_music_current_note = 0U;
  app_music_last_dir = 0U;
  app_music_last_accept_tick = 0U;
  app_music_next_allowed_tick = 0U;
  app_music_expected_note = 0U;
  app_music_expected_dir = 0U;
  app_music_last_played_note = 0U;

  app_music_work_event_seq_seen = mgc_work_mode_event_seq;
  app_music_stroke_event_seq_seen = mgc_stroke_event_seq;
  app_rule_music_event_seq_seen = mgc_stroke_event_seq;
  app_ai_music_event_seq_seen = ai_rt_event_seq;

  App_MusicRefreshPrompt();
}


static void App_MusicUpdateOledTitle(void)
{
  if (app_music_source == APP_MUSIC_SOURCE_SD)
  {
    OLED_UI_SetMusicTitle(1U, MusicAgent_GetName());
  }
  else
  {
    OLED_UI_SetMusicTitle(0U, "DANGO");
  }
}


static void App_MusicBuildPath(uint8_t song_index, char *path, uint8_t size)
{
  uint8_t n;

  if ((path == NULL) || (size < 20U))
  {
    return;
  }

  n = (uint8_t)(song_index + 1U);
  if (n > 99U)
  {
    n = 1U;
  }

  /* Fixed 8.3 compatible path: 0:/music/song01.ams ... song09.ams */
  path[0]  = '0';
  path[1]  = ':';
  path[2]  = '/';
  path[3]  = 'm';
  path[4]  = 'u';
  path[5]  = 's';
  path[6]  = 'i';
  path[7]  = 'c';
  path[8]  = '/';
  path[9]  = 's';
  path[10] = 'o';
  path[11] = 'n';
  path[12] = 'g';
  path[13] = (char)('0' + (n / 10U));
  path[14] = (char)('0' + (n % 10U));
  path[15] = '.';
  path[16] = 'a';
  path[17] = 'm';
  path[18] = 's';
  path[19] = '\0';
}


static uint8_t App_MusicTryLoadSongIndex(uint8_t song_index)
{
  char path[APP_MUSIC_SD_PATH_SIZE];
  uint8_t ok;

  if (song_index >= APP_MUSIC_SD_SONG_MAX)
  {
    song_index = 0U;
  }

  App_MusicBuildPath(song_index, path, (uint8_t)sizeof(path));
  app_music_sd_load_attempt_count++;
  ok = MusicAgent_LoadSong(path);

  if (ok != 0U)
  {
    uint8_t i;

    app_music_source = APP_MUSIC_SOURCE_SD;
    app_music_selected = song_index;
    app_music_sd_song_index = song_index;
    app_music_sd_song_loaded_index = song_index;
    app_music_effective_count = MusicAgent_GetNoteCount();
    app_music_sd_load_ok_count++;

    for (i = 0U; i < APP_MUSIC_SD_PATH_SIZE; i++)
    {
      app_music_current_path[i] = path[i];
      if (path[i] == '\0')
      {
        break;
      }
    }
    if (i >= APP_MUSIC_SD_PATH_SIZE)
    {
      app_music_current_path[APP_MUSIC_SD_PATH_SIZE - 1U] = '\0';
    }

    MIDI_SetInstrument(SYNTH_MIDI_CHANNEL, SYNTH_PROGRAM_MUSIC_BOX);
    App_UpdateRecommendedScale();
    App_MusicUpdateOledTitle();
    return 1U;
  }

  app_music_sd_load_fail_count++;
  return 0U;
}


static uint8_t App_MusicLoadFirstAvailableSD(void)
{
  uint8_t i;

  for (i = 0U; i < APP_MUSIC_SD_SONG_MAX; i++)
  {
    if (App_MusicTryLoadSongIndex(i) != 0U)
    {
      return 1U;
    }
    app_music_sd_song_missing_count++;
  }

  app_music_source = APP_MUSIC_SOURCE_BUILTIN;
  app_music_selected = 0U;
  app_music_sd_song_loaded_index = 0xFFU;
  app_music_effective_count = APP_MUSIC_NOTE_COUNT;
  MIDI_SetInstrument(SYNTH_MIDI_CHANNEL, SYNTH_PROGRAM_MUSIC_BOX);
  App_UpdateRecommendedScale();
  App_MusicUpdateOledTitle();
  return 0U;
}


static uint8_t App_MusicSwitchSDSongByPAJ(uint8_t gesture)
{
  uint8_t base;
  uint8_t step;
  uint8_t idx;

  if ((gesture != PAJ_GESTURE_LEFT) && (gesture != PAJ_GESTURE_RIGHT))
  {
    return 0U;
  }

  if (app_music_source == APP_MUSIC_SOURCE_SD)
  {
    base = app_music_selected;
  }
  else
  {
    base = 0U;
  }

  for (step = 1U; step <= APP_MUSIC_SD_SONG_MAX; step++)
  {
    if (gesture == PAJ_GESTURE_RIGHT)
    {
      idx = (uint8_t)(base + step);
      while (idx >= APP_MUSIC_SD_SONG_MAX)
      {
        idx = (uint8_t)(idx - APP_MUSIC_SD_SONG_MAX);
      }
    }
    else
    {
      idx = (uint8_t)(base + APP_MUSIC_SD_SONG_MAX - step);
      while (idx >= APP_MUSIC_SD_SONG_MAX)
      {
        idx = (uint8_t)(idx - APP_MUSIC_SD_SONG_MAX);
      }
    }

    if (App_MusicTryLoadSongIndex(idx) != 0U)
    {
      app_music_note_index = 0U;
      app_music_current_note = 0U;
      app_music_expected_note = 0U;
      app_music_expected_dir = 0U;
      app_music_last_accept_tick = 0U;
      app_music_next_allowed_tick = 0U;
      app_music_sd_song_switch_count++;
      App_MusicRefreshPrompt();
      return 1U;
    }
  }

  /* Do not jump from SD song library to built-in music while switching songs. */
  app_music_sd_song_switch_fail_count++;
  if (app_music_source != APP_MUSIC_SOURCE_SD)
  {
    app_music_source = APP_MUSIC_SOURCE_BUILTIN;
    app_music_effective_count = APP_MUSIC_NOTE_COUNT;
    App_MusicUpdateOledTitle();
    App_MusicRefreshPrompt();
  }
  return 0U;
}


static void App_SelectMusic(uint8_t music_id)
{
  if (music_id >= APP_MUSIC_SELECT_COUNT)
  {
    music_id = 0U;
  }

  app_music_selected = music_id;
  app_music_note_index = 0U;
  app_music_current_note = 0U;
  app_music_expected_note = 0U;
  app_music_expected_dir = 0U;
  app_music_last_accept_tick = 0U;
  app_music_next_allowed_tick = 0U;

  MIDI_SetInstrument(SYNTH_MIDI_CHANNEL, SYNTH_PROGRAM_MUSIC_BOX);
  App_UpdateRecommendedScale();
  App_MusicUpdateOledTitle();
  App_MusicRefreshPrompt();
}


static uint8_t App_MusicTransformNote(uint8_t note)
{
  /* PAJ left/right switches song files. PAJ clockwise / anticlockwise changes
     the global octave scale used by mode 0 and mode 1. */
  return App_ApplyScaleToNote(note);
}




static uint16_t App_MusicGetCount(void)
{
  uint16_t count;

  if ((app_music_source == APP_MUSIC_SOURCE_SD) && (MusicAgent_IsLoaded() != 0U))
  {
    count = MusicAgent_GetNoteCount();
    if (count > 0U)
    {
      return count;
    }
  }

  return APP_MUSIC_NOTE_COUNT;
}


static uint8_t App_MusicGetRawNoteAt(uint16_t index)
{
  uint16_t count;

  if ((app_music_source == APP_MUSIC_SOURCE_SD) && (MusicAgent_IsLoaded() != 0U))
  {
    count = MusicAgent_GetNoteCount();
    if (count > 0U)
    {
      while (index >= count)
      {
        index = (uint16_t)(index - count);
      }
      return MusicAgent_GetNote(index);
    }
  }

  while (index >= APP_MUSIC_NOTE_COUNT)
  {
    index = (uint16_t)(index - APP_MUSIC_NOTE_COUNT);
  }
  return app_music_score[index];
}


static uint16_t App_MusicGetDurationAt(uint16_t index)
{
  uint16_t count;
  uint16_t duration_ms;

  if ((app_music_source == APP_MUSIC_SOURCE_SD) && (MusicAgent_IsLoaded() != 0U))
  {
    count = MusicAgent_GetNoteCount();
    if (count > 0U)
    {
      while (index >= count)
      {
        index = (uint16_t)(index - count);
      }

      duration_ms = MusicAgent_GetDurationMs(index);
      if (duration_ms > 0U)
      {
        return duration_ms;
      }
    }
  }

  return APP_MUSIC_NOTE_DURATION_MS;
}


static uint8_t App_MusicGetVelocityAt(uint16_t index)
{
  uint16_t count;
  uint8_t velocity;

  if ((app_music_source == APP_MUSIC_SOURCE_SD) && (MusicAgent_IsLoaded() != 0U))
  {
    count = MusicAgent_GetNoteCount();
    if (count > 0U)
    {
      while (index >= count)
      {
        index = (uint16_t)(index - count);
      }

      velocity = MusicAgent_GetVelocity(index);
      if (velocity > 0U)
      {
        return velocity;
      }
    }
  }

  return SYNTH_NOTE_VELOCITY;
}


static void App_MusicLoadFromSD(void)
{
  if (App_MusicLoadFirstAvailableSD() == 0U)
  {
    app_music_source = APP_MUSIC_SOURCE_BUILTIN;
    app_music_effective_count = APP_MUSIC_NOTE_COUNT;
    App_UpdateRecommendedScale();
    App_MusicUpdateOledTitle();
  }
}


static uint8_t App_MusicNoteToDir(uint8_t note)
{
  /*
     Mode 1 has no manual small-mode switch.
     Direction is derived only from the required note:
       DO / SOL  -> RIGHT
       RE / LA   -> LEFT
       MI / SI   -> UP
       FA / DO+  -> DOWN

     Scheme A for 74U / D5: display RE+ and use LEFT, same as RE.
  */
  switch ((uint8_t)(note % 12U))
  {
    case 0U:  /* C: DO / DO+ */
      if (note >= 72U)
      {
        return MGC3130_WORK_MODE_DOWN;
      }
      return MGC3130_WORK_MODE_RIGHT;

    case 2U:  /* D: RE / RE+ */
      return MGC3130_WORK_MODE_LEFT;

    case 4U:  /* E: MI / MI+ */
      return MGC3130_WORK_MODE_UP;

    case 5U:  /* F: FA / FA+ */
      return MGC3130_WORK_MODE_DOWN;

    case 7U:  /* G: SOL / SOL+ */
      return MGC3130_WORK_MODE_RIGHT;

    case 9U:  /* A: LA / LA+ */
      return MGC3130_WORK_MODE_LEFT;

    case 11U: /* B: SI / SI+ */
      return MGC3130_WORK_MODE_UP;

    default:
      return 0U;
  }
}


static uint8_t App_MusicPeekNote(uint8_t offset)
{
  uint16_t idx;
  uint16_t count;
  uint8_t note;

  count = App_MusicGetCount();
  if (count == 0U)
  {
    return 0U;
  }

  idx = (uint16_t)app_music_note_index + (uint16_t)offset;
  while (idx >= count)
  {
    idx = (uint16_t)(idx - count);
  }

  note = App_MusicGetRawNoteAt(idx);
  return App_MusicTransformNote(note);
}


static uint8_t App_MusicPeekDir(uint8_t offset)
{
  return App_MusicNoteToDir(App_MusicPeekNote(offset));
}


static void App_MusicRefreshPrompt(void)
{
  uint8_t note;
  uint16_t count;

  count = App_MusicGetCount();
  if (count == 0U)
  {
    app_music_expected_note = 0U;
    app_music_expected_dir = 0U;
    app_music_current_note = 0U;
    app_music_last_dir = 0U;
    app_music_unsupported_note_count++;
    return;
  }

  if ((uint16_t)app_music_note_index >= count)
  {
    app_music_note_index = 0U;
  }

  note = App_MusicGetRawNoteAt(app_music_note_index);
  note = App_MusicTransformNote(note);

  app_music_expected_note = note;
  app_music_expected_dir = App_MusicNoteToDir(note);

  /* app_music_current_note is used by OLED_UI_Task() as NEXT note in mode 1. */
  app_music_current_note = app_music_expected_note;
  app_music_last_dir = app_music_expected_dir;
  app_music_prompt_update_count++;

  OLED_UI_SetMusicArrowQueue(App_MusicPeekDir(0U),
                             App_MusicPeekDir(1U),
                             App_MusicPeekDir(2U),
                             App_MusicPeekDir(3U));

  if (app_music_expected_dir == 0U)
  {
    app_music_unsupported_note_count++;
  }
}


static void App_MusicPlayExpected(uint8_t dir)
{
  uint8_t note;
  uint8_t played_index;
  uint16_t count;
  uint16_t duration_ms;
  uint8_t velocity;

  note = app_music_expected_note;
  if ((note == 0U) || (app_music_expected_dir == 0U))
  {
    app_music_unsupported_note_count++;
    return;
  }

  if (dir != app_music_expected_dir)
  {
    /* Wrong gesture: silent ignore.  Do not show WRONG and do not advance. */
    app_music_wrong_count++;
    return;
  }

  played_index = (uint8_t)(app_music_note_index + 1U);
  duration_ms = App_MusicGetDurationAt(app_music_note_index);
  velocity = App_MusicGetVelocityAt(app_music_note_index);

  app_music_last_played_note = note;
  app_music_current_note = note;
  app_music_last_dir = dir;

  Synth_PlayNoteTimedEx(note, velocity, duration_ms);
  LightRGB_Mode1Music(note, played_index, velocity);

  app_music_play_count++;
  app_music_correct_count++;

  count = App_MusicGetCount();
  app_music_note_index++;
  if ((count == 0U) || ((uint16_t)app_music_note_index >= count))
  {
    app_music_note_index = 0U;
    app_music_loop_count++;
  }

  App_MusicRefreshPrompt();
}


static void App_PlayGameStartMusic(void)
{
  /*
     Short game-start jingle.
     Uses square lead style instrument.
     Notes:
       C5  = 72
       E5  = 76
       G5  = 79
       C6  = 84
       G5  = 79
       C6  = 84
  */

  Synth_StopCurrentNote();

  MIDI_SetInstrument(SYNTH_MIDI_CHANNEL, SYNTH_PROGRAM_GAME_LEAD);
  HAL_Delay(5);

  Synth_PlayNoteTimedEx(72U, 105U, 90U);
  HAL_Delay(105U);
  Synth_Task();

  Synth_PlayNoteTimedEx(76U, 110U, 90U);
  HAL_Delay(105U);
  Synth_Task();

  Synth_PlayNoteTimedEx(79U, 115U, 110U);
  HAL_Delay(125U);
  Synth_Task();

  Synth_PlayNoteTimedEx(84U, 120U, 150U);
  HAL_Delay(170U);
  Synth_Task();

  Synth_PlayNoteTimedEx(79U, 110U, 80U);
  HAL_Delay(95U);
  Synth_Task();

  Synth_PlayNoteTimedEx(84U, 125U, 220U);
  HAL_Delay(240U);
  Synth_Task();

  Synth_StopCurrentNote();
}

static void App_HandleMusicGesture(void)
{
  uint8_t dir = 0U;
  uint32_t now_tick;

  /*
     Mode 1 guided prompt:
     - Prefer mgc_stroke_event_seq when the normal stroke detector fires.
     - If that stricter detector misses, accept mgc_work_mode_event_seq as a
       fallback so mode 1 feels easier than free-play mode.
     - Wrong direction is silently ignored: no sound, no prompt change.
  */
  if (app_big_mode != APP_BIG_MODE_MUSIC)
  {
    app_music_stroke_event_seq_seen = mgc_stroke_event_seq;
    app_music_work_event_seq_seen = mgc_work_mode_event_seq;
    app_rule_music_event_seq_seen = mgc_stroke_event_seq;
    app_ai_music_event_seq_seen = ai_rt_event_seq;
    return;
  }

  if (mgc_stroke_event_seq != app_music_stroke_event_seq_seen)
  {
    app_music_stroke_event_seq_seen = mgc_stroke_event_seq;
    app_rule_music_event_seq_seen = mgc_stroke_event_seq;
    dir = mgc_stroke_last_dir;
    app_music_stroke_source_count++;
  }
  else if (mgc_work_mode_event_seq != app_music_work_event_seq_seen)
  {
    app_music_work_event_seq_seen = mgc_work_mode_event_seq;
    dir = mgc_work_mode;
    app_music_work_fallback_count++;
  }
  else
  {
    return;
  }

  app_stroke_dir = dir;

  if ((dir < MGC3130_WORK_MODE_UP) || (dir > MGC3130_WORK_MODE_LEFT))
  {
    return;
  }

  app_music_gesture_count++;
  now_tick = HAL_GetTick();

  /* Swallow paired stroke/work-mode events from the same physical movement.
     This keeps the relaxed mode-1 fallback from double-counting one stroke. */
  app_music_stroke_event_seq_seen = mgc_stroke_event_seq;
  app_music_work_event_seq_seen = mgc_work_mode_event_seq;

  if ((app_music_next_allowed_tick != 0U) &&
      ((int32_t)(now_tick - app_music_next_allowed_tick) < 0))
  {
    app_music_interval_ignore_count++;
    return;
  }

  if (dir != app_music_expected_dir)
  {
    /* Wrong direction: silent ignore. */
    app_music_wrong_count++;
    return;
  }

  if ((now_tick - app_music_last_accept_tick) < APP_MUSIC_GESTURE_LOCK_MS)
  {
    app_music_fast_ignore_count++;
    return;
  }

  app_music_last_accept_tick = now_tick;
  app_music_next_allowed_tick = (uint32_t)(now_tick + APP_MUSIC_NOTE_INTERVAL_MS);
  app_rule_music_trigger_count++;

  App_MusicPlayExpected(dir);
}


/* ===================== Mode 2 rhythm game ===================== */

static int32_t App_Abs32(int32_t v)
{
  return (v < 0) ? -v : v;
}


static uint8_t App_GameDirToNote(uint8_t dir)
{
  /* Base prompt note for direction-only fallback and light cue. */
  switch (dir)
  {
    case MGC3130_WORK_MODE_RIGHT: return 60U;  /* Do */
    case MGC3130_WORK_MODE_LEFT:  return 62U;  /* Re */
    case MGC3130_WORK_MODE_UP:    return 64U;  /* Mi */
    case MGC3130_WORK_MODE_DOWN:  return 65U;  /* Fa */
    default: return 0U;
  }
}


static uint8_t App_GameNoteToDir(uint8_t note)
{
  /*
     Game mode does NOT apply octave scale switching.
     Difficulty 1 and 2 both map the current song note to four game directions:
       DO / SOL      -> RIGHT
       RE / LA       -> LEFT
       MI / SI       -> UP
       FA / HIGH-DO  -> DOWN
     Difficulty 2 is harder by timing window/speed, not by octave shifting.
  */
  switch ((uint8_t)(note % 12U))
  {
    case 0U:
      if (note >= 72U)
      {
        return MGC3130_WORK_MODE_DOWN;
      }
      return MGC3130_WORK_MODE_RIGHT;

    case 2U:
      return MGC3130_WORK_MODE_LEFT;

    case 4U:
      return MGC3130_WORK_MODE_UP;

    case 5U:
      return MGC3130_WORK_MODE_DOWN;

    case 7U:
      return MGC3130_WORK_MODE_RIGHT;

    case 9U:
      return MGC3130_WORK_MODE_LEFT;

    case 11U:
      return MGC3130_WORK_MODE_UP;

    default:
      return 0U;
  }
}


static void App_GameRefreshSource(void)
{
  uint16_t count;

  if ((app_music_source == APP_MUSIC_SOURCE_SD) && (MusicAgent_IsLoaded() != 0U))
  {
    count = MusicAgent_GetNoteCount();
    if (count > 0U)
    {
      app_game_source = APP_MUSIC_SOURCE_SD;
      app_game_effective_count = count;
      return;
    }
  }

  app_game_source = APP_MUSIC_SOURCE_BUILTIN;
  app_game_effective_count = APP_MUSIC_NOTE_COUNT;
}


static uint16_t App_GameGetCount(void)
{
  App_GameRefreshSource();
  return app_game_effective_count;
}


static uint8_t App_GameGetRawNoteAt(uint16_t index)
{
  uint16_t count;

  App_GameRefreshSource();

  if ((app_game_source == APP_MUSIC_SOURCE_SD) && (MusicAgent_IsLoaded() != 0U))
  {
    count = MusicAgent_GetNoteCount();
    if (count > 0U)
    {
      while (index >= count)
      {
        index = (uint16_t)(index - count);
      }
      return MusicAgent_GetNote(index);
    }
  }

  while (index >= APP_MUSIC_NOTE_COUNT)
  {
    index = (uint16_t)(index - APP_MUSIC_NOTE_COUNT);
  }
  return app_music_score[index];
}


static uint16_t App_GameGetDurationAt(uint16_t index)
{
  uint16_t count;
  uint16_t duration_ms;

  App_GameRefreshSource();

  if ((app_game_source == APP_MUSIC_SOURCE_SD) && (MusicAgent_IsLoaded() != 0U))
  {
    count = MusicAgent_GetNoteCount();
    if (count > 0U)
    {
      while (index >= count)
      {
        index = (uint16_t)(index - count);
      }
      duration_ms = MusicAgent_GetDurationMs(index);
      if (duration_ms > 0U)
      {
        return duration_ms;
      }
    }
  }

  return APP_MUSIC_NOTE_DURATION_MS;
}


static uint8_t App_GameGetVelocityAt(uint16_t index)
{
  uint16_t count;
  uint8_t velocity;

  App_GameRefreshSource();

  if ((app_game_source == APP_MUSIC_SOURCE_SD) && (MusicAgent_IsLoaded() != 0U))
  {
    count = MusicAgent_GetNoteCount();
    if (count > 0U)
    {
      while (index >= count)
      {
        index = (uint16_t)(index - count);
      }
      velocity = MusicAgent_GetVelocity(index);
      if (velocity > 0U)
      {
        return velocity;
      }
    }
  }

  return SYNTH_NOTE_VELOCITY;
}


static void App_GameSetTimingFromDuration(uint16_t duration_ms)
{
  uint32_t fly_ms;

  /* Convert music note duration to a human-playable falling-window time. */
  fly_ms = (uint32_t)duration_ms * 4U;

  if (fly_ms < APP_GAME_FLY_MIN_MS)
  {
    fly_ms = APP_GAME_FLY_MIN_MS;
  }
  else if (fly_ms > APP_GAME_FLY_MAX_MS)
  {
    fly_ms = APP_GAME_FLY_MAX_MS;
  }

  if (app_game_difficulty >= APP_GAME_DIFFICULTY_HARD)
  {
    fly_ms = (fly_ms * 82U) / 100U;
    if (fly_ms < APP_GAME_FLY_MIN_MS)
    {
      fly_ms = APP_GAME_FLY_MIN_MS;
    }
    app_game_current_perfect_window_ms = APP_GAME_HARD_PERFECT_MS;
    app_game_current_good_window_ms = APP_GAME_HARD_GOOD_MS;
  }
  else
  {
    app_game_current_perfect_window_ms = APP_GAME_EASY_PERFECT_MS;
    app_game_current_good_window_ms = APP_GAME_EASY_GOOD_MS;
  }

  app_game_current_fly_ms = fly_ms;

  if (fly_ms > APP_GAME_JUDGE_OFFSET_MS)
  {
    app_game_current_judge_center_ms = fly_ms - APP_GAME_JUDGE_OFFSET_MS;
  }
  else
  {
    app_game_current_judge_center_ms = APP_GAME_JUDGE_MIN_MS;
  }

  if (app_game_current_judge_center_ms < APP_GAME_JUDGE_MIN_MS)
  {
    app_game_current_judge_center_ms = APP_GAME_JUDGE_MIN_MS;
  }
}


static void App_GameUpdateOledInfo(void)
{
  OLED_UI_SetGameInfo(app_game_score,
                      app_game_difficulty,
                      app_game_source,
                      app_music_selected,
                      app_game_target_dir,
                      app_game_target_note,
                      app_game_note_index,
                      app_game_result,
                      (uint8_t)app_game_combo);
}


static void App_GameReset(void)
{
  uint32_t now_tick = HAL_GetTick();

  App_GameRefreshSource();
  App_GameSetTimingFromDuration(APP_MUSIC_NOTE_DURATION_MS);

  app_game_score = 0U;
  app_game_combo = 0U;
  app_game_best_combo = 0U;
  app_game_state = APP_GAME_STATE_READY;
  app_game_target_note = App_GameGetRawNoteAt(0U);
  app_game_target_dir = App_GameNoteToDir(app_game_target_note);
  if (app_game_target_dir == 0U)
  {
    app_game_target_dir = MGC3130_WORK_MODE_RIGHT;
    app_game_target_note = App_GameDirToNote(app_game_target_dir);
  }
  app_game_result = APP_GAME_RESULT_NONE;
  app_game_progress = 0U;
  app_game_note_index = 0U;
  app_game_last_input_dir = 0U;
  app_game_spawn_tick = now_tick;
  app_game_judge_tick = now_tick + app_game_current_judge_center_ms;
  app_game_result_tick = now_tick;
  app_game_last_input_tick = 0U;
  app_game_stroke_event_seq_seen = mgc_stroke_event_seq;
  app_game_work_event_seq_seen = mgc_work_mode_event_seq;

  App_GameUpdateOledInfo();
  LightRGB_Mode2Game(app_game_target_dir, LIGHT_RGB_GAME_STATE_READY, LIGHT_RGB_GAME_RESULT_NONE, 0U, 0U);
}


static void App_GameSpawnNext(void)
{
  uint32_t now_tick = HAL_GetTick();
  uint16_t count;
  uint16_t try_count;
  uint16_t idx;
  uint8_t note;
  uint8_t dir;

  count = App_GameGetCount();
  if (count == 0U)
  {
    count = 1U;
  }

  if (app_game_note_index >= count)
  {
    app_game_note_index = 0U;
  }

  note = 0U;
  dir = 0U;
  idx = app_game_note_index;

  for (try_count = 0U; try_count < count; try_count++)
  {
    note = App_GameGetRawNoteAt(idx);
    dir = App_GameNoteToDir(note);
    if (dir != 0U)
    {
      break;
    }

    idx++;
    if (idx >= count)
    {
      idx = 0U;
    }
  }

  if (dir == 0U)
  {
    dir = MGC3130_WORK_MODE_RIGHT;
    note = App_GameDirToNote(dir);
  }

  app_game_note_index = idx;
  app_game_target_note = note;
  app_game_target_dir = dir;
  app_game_target_duration_ms = App_GameGetDurationAt(idx);
  app_game_target_velocity = App_GameGetVelocityAt(idx);
  App_GameSetTimingFromDuration(app_game_target_duration_ms);

  app_game_note_index++;
  if (app_game_note_index >= count)
  {
    app_game_note_index = 0U;
  }

  app_game_result = APP_GAME_RESULT_NONE;
  app_game_progress = 0U;
  app_game_state = APP_GAME_STATE_FLYING;
  app_game_spawn_tick = now_tick;
  app_game_judge_tick = now_tick + app_game_current_judge_center_ms;
  app_game_result_tick = 0U;
  app_game_spawn_count++;

  /* Quiet cue: raw song note only. No octave-scale transform in game mode. */
  if (app_game_target_note != 0U)
  {
    Synth_PlayNoteTimedEx(app_game_target_note, 58U, 95U);
  }

  App_GameUpdateOledInfo();
  LightRGB_Mode2Game(app_game_target_dir, LIGHT_RGB_GAME_STATE_FLYING, LIGHT_RGB_GAME_RESULT_NONE, 0U, (uint8_t)app_game_combo);
}


static void App_GameFinish(uint8_t result)
{
  app_game_result = result;
  app_game_state = APP_GAME_STATE_RESULT;
  app_game_result_tick = HAL_GetTick();

  if (result == APP_GAME_RESULT_PERFECT)
  {
    if (app_game_target_note != 0U)
    {
      Synth_PlayNoteTimedEx(app_game_target_note, app_game_target_velocity, app_game_target_duration_ms);
    }
    app_game_score += 100U;
    app_game_combo++;
    app_game_perfect_count++;
    app_game_hit_count++;
  }
  else if (result == APP_GAME_RESULT_GOOD)
  {
    if (app_game_target_note != 0U)
    {
      Synth_PlayNoteTimedEx(app_game_target_note, (uint8_t)((uint16_t)app_game_target_velocity * 80U / 100U), app_game_target_duration_ms);
    }
    app_game_score += 60U;
    app_game_combo++;
    app_game_good_count++;
    app_game_hit_count++;
  }
  else if (result == APP_GAME_RESULT_WRONG)
  {
    Synth_PlayNoteTimedEx(55U, 70U, 130U);
    app_game_combo = 0U;
    app_game_wrong_count++;
  }
  else
  {
    Synth_PlayNoteTimedEx(48U, 60U, 130U);
    app_game_combo = 0U;
    app_game_miss_count++;
  }

  if (app_game_combo > app_game_best_combo)
  {
    app_game_best_combo = app_game_combo;
  }

  App_GameUpdateOledInfo();
  LightRGB_Mode2Game(app_game_target_dir, LIGHT_RGB_GAME_STATE_RESULT, result, app_game_progress, (uint8_t)app_game_combo);
}


static uint8_t App_GameRelaxedDirMatch(uint8_t target_dir)
{
  int32_t dx;
  int32_t dy;
  int32_t ax;
  int32_t ay;

  dx = mgc_work_dx;
  dy = mgc_work_dy;
  ax = App_Abs32(dx);
  ay = App_Abs32(dy);

  if (target_dir == MGC3130_WORK_MODE_RIGHT)
  {
    if ((dx >= APP_GAME_RELAX_AXIS_MIN) && (ay <= APP_GAME_RELAX_OTHER_MAX))
    {
      return 1U;
    }
  }
  else if (target_dir == MGC3130_WORK_MODE_LEFT)
  {
    if ((dx <= -APP_GAME_RELAX_AXIS_MIN) && (ay <= APP_GAME_RELAX_OTHER_MAX))
    {
      return 1U;
    }
  }
  else if (target_dir == MGC3130_WORK_MODE_UP)
  {
    if ((dy >= APP_GAME_RELAX_AXIS_MIN) && (ax <= APP_GAME_RELAX_OTHER_MAX))
    {
      return 1U;
    }
  }
  else if (target_dir == MGC3130_WORK_MODE_DOWN)
  {
    if ((dy <= -APP_GAME_RELAX_AXIS_MIN) && (ax <= APP_GAME_RELAX_OTHER_MAX))
    {
      return 1U;
    }
  }

  return 0U;
}


static void App_GameHandleGesture(uint8_t dir)
{
  uint32_t now_tick = HAL_GetTick();
  int32_t err;

  if ((dir < MGC3130_WORK_MODE_UP) || (dir > MGC3130_WORK_MODE_LEFT))
  {
    return;
  }

  if ((now_tick - app_game_last_input_tick) < APP_GAME_INPUT_LOCK_MS)
  {
    return;
  }
  app_game_last_input_tick = now_tick;
  app_game_last_input_dir = dir;

  if ((app_game_state != APP_GAME_STATE_FLYING) && (app_game_state != APP_GAME_STATE_JUDGE))
  {
    return;
  }

  err = App_Abs32((int32_t)now_tick - (int32_t)app_game_judge_tick);

  if ((uint32_t)err > app_game_current_good_window_ms)
  {
    /* Too early / too late: ignore instead of immediately punishing. */
    return;
  }

  /* Relaxed game-mode direction decision.
     Mode 0 remains strict; mode 2 accepts a slightly looser DOWN/UP/LEFT/RIGHT
     trend from work_mode/work_dx/work_dy so rhythm prompts are easier to hit. */
  if ((dir != app_game_target_dir) &&
      ((mgc_work_mode == app_game_target_dir) ||
       (App_GameRelaxedDirMatch(app_game_target_dir) != 0U)))
  {
    dir = app_game_target_dir;
    app_game_relaxed_accept_count++;
  }

  if (dir != app_game_target_dir)
  {
    App_GameFinish(APP_GAME_RESULT_WRONG);
    return;
  }

  if ((uint32_t)err <= app_game_current_perfect_window_ms)
  {
    App_GameFinish(APP_GAME_RESULT_PERFECT);
  }
  else
  {
    App_GameFinish(APP_GAME_RESULT_GOOD);
  }
}


static void App_GameTask(void)
{
  uint32_t now_tick;
  uint32_t elapsed;
  uint8_t progress;

  if (app_big_mode != APP_BIG_MODE_GAME)
  {
    app_game_stroke_event_seq_seen = mgc_stroke_event_seq;
    app_game_work_event_seq_seen = mgc_work_mode_event_seq;
    return;
  }

  now_tick = HAL_GetTick();

  if (mgc_stroke_event_seq != app_game_stroke_event_seq_seen)
  {
    app_game_stroke_event_seq_seen = mgc_stroke_event_seq;
    app_game_work_event_seq_seen = mgc_work_mode_event_seq;
    App_GameHandleGesture(mgc_stroke_last_dir);
  }
  else if (mgc_work_mode_event_seq != app_game_work_event_seq_seen)
  {
    app_game_work_event_seq_seen = mgc_work_mode_event_seq;
    app_game_work_fallback_count++;
    App_GameHandleGesture(mgc_work_mode);
  }

  if (app_game_state == APP_GAME_STATE_READY)
  {
    App_GameUpdateOledInfo();
    LightRGB_Mode2Game(app_game_target_dir, LIGHT_RGB_GAME_STATE_READY, LIGHT_RGB_GAME_RESULT_NONE, 0U, (uint8_t)app_game_combo);

    if ((now_tick - app_game_spawn_tick) >= APP_GAME_READY_MS)
    {
      App_GameSpawnNext();
    }
    return;
  }

  if ((app_game_state == APP_GAME_STATE_FLYING) || (app_game_state == APP_GAME_STATE_JUDGE))
  {
    elapsed = now_tick - app_game_spawn_tick;
    progress = (uint8_t)((elapsed * (LIGHT_RGB_LED_COUNT - 1U)) / app_game_current_fly_ms);
    if (progress >= LIGHT_RGB_LED_COUNT)
    {
      progress = (uint8_t)(LIGHT_RGB_LED_COUNT - 1U);
    }
    app_game_progress = progress;

    if (elapsed >= (app_game_current_judge_center_ms - app_game_current_good_window_ms))
    {
      app_game_state = APP_GAME_STATE_JUDGE;
    }
    else
    {
      app_game_state = APP_GAME_STATE_FLYING;
    }

    App_GameUpdateOledInfo();
    LightRGB_Mode2Game(app_game_target_dir,
                       (app_game_state == APP_GAME_STATE_JUDGE) ? LIGHT_RGB_GAME_STATE_JUDGE : LIGHT_RGB_GAME_STATE_FLYING,
                       LIGHT_RGB_GAME_RESULT_NONE,
                       app_game_progress,
                       (uint8_t)app_game_combo);

    if (now_tick > (app_game_judge_tick + app_game_current_good_window_ms))
    {
      App_GameFinish(APP_GAME_RESULT_MISS);
    }
    return;
  }

  if (app_game_state == APP_GAME_STATE_RESULT)
  {
    App_GameUpdateOledInfo();
    LightRGB_Mode2Game(app_game_target_dir, LIGHT_RGB_GAME_STATE_RESULT, app_game_result, app_game_progress, (uint8_t)app_game_combo);

    if ((now_tick - app_game_result_tick) >= APP_GAME_RESULT_MS)
    {
      App_GameSpawnNext();
    }
  }
}


static void App_GameAdjustDifficultyByPAJ(uint8_t gesture)
{
  uint8_t old_difficulty;

  old_difficulty = app_game_difficulty;

  /* Boundary direction is fixed:
     difficulty 1 --LEFT--> difficulty 2; RIGHT does nothing at 1.
     difficulty 2 --RIGHT-> difficulty 1; LEFT  does nothing at 2. */
  if (gesture == PAJ_GESTURE_LEFT)
  {
    if (app_game_difficulty < APP_GAME_DIFFICULTY_MAX)
    {
      app_game_difficulty++;
    }
  }
  else if (gesture == PAJ_GESTURE_RIGHT)
  {
    if (app_game_difficulty > APP_GAME_DIFFICULTY_MIN)
    {
      app_game_difficulty--;
    }
  }

  if (old_difficulty != app_game_difficulty)
  {
    app_game_difficulty_change_count++;
    App_GameReset();
  }
  else
  {
    App_GameUpdateOledInfo();
  }
}


static uint8_t App_GameSwitchSongByPAJ(uint8_t gesture)
{
  uint8_t converted_gesture;

  if (gesture == PAJ_GESTURE_CLOCKWISE)
  {
    converted_gesture = PAJ_GESTURE_RIGHT;
  }
  else if (gesture == PAJ_GESTURE_ANTICLOCKWISE)
  {
    converted_gesture = PAJ_GESTURE_LEFT;
  }
  else
  {
    return 0U;
  }

  if (App_MusicSwitchSDSongByPAJ(converted_gesture) != 0U)
  {
    app_game_song_switch_count++;
    App_GameReset();
    return 1U;
  }

  App_GameRefreshSource();
  App_GameUpdateOledInfo();
  return 0U;
}


/* ===================== Button mode control ===================== */

static uint8_t Button_ReadPressed(GPIO_TypeDef *port, uint16_t pin)
{
  /*
     KEY0 / KEY1 / KEY2 are configured as GPIO input + pull-up.
     ALIENTEK board keys are low-level active:
       released = GPIO_PIN_SET
       pressed  = GPIO_PIN_RESET
  */
  return (HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_RESET) ? 1U : 0U;
}


static void Button_UpdateOne(App_Button_t *button, uint32_t now_tick)
{
  uint8_t raw_now;

  raw_now = Button_ReadPressed(button->port, button->pin);

  button->press_event = 0;
  button->release_event = 0;

  if (raw_now != button->raw_pressed)
  {
    button->raw_pressed = raw_now;
    button->last_raw_change_tick = now_tick;
  }

  if ((now_tick - button->last_raw_change_tick) >= BUTTON_DEBOUNCE_MS)
  {
    if (button->stable_pressed != button->raw_pressed)
    {
      button->last_stable_pressed = button->stable_pressed;
      button->stable_pressed = button->raw_pressed;

      if (button->stable_pressed != 0U)
      {
        button->press_event = 1U;
      }
      else
      {
        button->release_event = 1U;
      }
    }
  }
}


static void App_ApplyBigModeCore(uint8_t new_mode)
{
  if (new_mode >= APP_BIG_MODE_COUNT)
  {
    new_mode = APP_BIG_MODE_NOTE;
  }

  if (app_big_mode == new_mode)
  {
    return;
  }

  app_big_mode = new_mode;
  app_big_mode_switch_count++;
  LightRGB_SetAppMode(app_big_mode);
  if (app_big_mode == APP_BIG_MODE_NOTE)
  {
    LightRGB_Mode0SetNoteGroup(app_note_group);
  }

  /*
     Mode switching must not trigger any speaker sound.
     It only changes mode, OLED/light state, and MIDI instrument.
     Real sound is still triggered by gesture events in mode 0/1/2.
  */
  if (app_big_mode == APP_BIG_MODE_MUSIC)
  {
    App_MusicReset();
    App_SelectMusic(app_music_selected);
  }
  else if (app_big_mode == APP_BIG_MODE_GAME)
  {
    MIDI_SetInstrument(SYNTH_MIDI_CHANNEL, SYNTH_PROGRAM_PIANO);
    Synth_StopCurrentNote();
    App_GameReset();
  }
  else
  {
    MIDI_SetInstrument(SYNTH_MIDI_CHANNEL, SYNTH_PROGRAM_PIANO);
  }
}


static void App_CycleBigMode(void)
{
  uint8_t new_mode;

  new_mode = (uint8_t)(app_big_mode + 1U);
  if (new_mode >= APP_BIG_MODE_COUNT)
  {
    new_mode = APP_BIG_MODE_NOTE;
  }

  App_ApplyBigModeCore(new_mode);
}


static void App_SetNoteGroup(uint8_t group)
{
  if (group == APP_NOTE_GROUP_2)
  {
    app_note_group = APP_NOTE_GROUP_2;
    app_vision_finger_mode = APP_FINGER_MODE_2;
  }
  else
  {
    app_note_group = APP_NOTE_GROUP_1;
    app_vision_finger_mode = APP_FINGER_MODE_1;
  }

  /* Keep the LED strips synchronized with the selected note sub-mode.
     Group 1 enables Do/Re/Mi/Fa. Group 2 enables Sol/La/Si/High-Do. */
  LightRGB_Mode0SetNoteGroup(app_note_group);
}


static uint8_t App_NoteGroupToIndex(uint8_t group)
{
  if (group == APP_NOTE_GROUP_2)
  {
    return 1U;
  }

  return 0U;
}


static uint8_t App_IndexToNoteGroup(uint8_t index)
{
  if ((index % APP_NOTE_GROUP_COUNT) == 1U)
  {
    return APP_NOTE_GROUP_2;
  }

  return APP_NOTE_GROUP_1;
}


static void App_CycleNoteGroupByPAJ(uint8_t gesture)
{
  uint8_t old_group;
  uint8_t old_index;
  uint8_t new_index;
  uint8_t new_group;

  old_group = app_note_group;
  old_index = App_NoteGroupToIndex(old_group);

  if (gesture == PAJ_GESTURE_LEFT)
  {
    if (old_index == 0U)
    {
      new_index = (uint8_t)(APP_NOTE_GROUP_COUNT - 1U);
    }
    else
    {
      new_index = (uint8_t)(old_index - 1U);
    }
  }
  else
  {
    new_index = (uint8_t)(old_index + 1U);
    if (new_index >= APP_NOTE_GROUP_COUNT)
    {
      new_index = 0U;
    }
  }

  new_group = App_IndexToNoteGroup(new_index);

  app_note_group_old = old_group;
  app_note_group_new = new_group;
  app_note_group_slide_dir = gesture;

  App_SetNoteGroup(new_group);
  app_note_group_cycle_count++;
}


static uint8_t App_PAJExpectedRaw0(uint8_t gesture)
{
  switch (gesture)
  {
    case PAJ_GESTURE_RIGHT:
      return APP_PAJ_RAW_RIGHT;

    case PAJ_GESTURE_LEFT:
      return APP_PAJ_RAW_LEFT;

    case PAJ_GESTURE_UP:
      return APP_PAJ_RAW_UP;

    case PAJ_GESTURE_DOWN:
      return APP_PAJ_RAW_DOWN;

    default:
      return 0U;
  }
}


static uint8_t App_PAJGestureIsCenterClean(uint8_t gesture)
{
  uint8_t raw0;
  uint8_t raw1;
  uint8_t expected_raw0;
  uint8_t opposite_raw0;

  if ((gesture == PAJ_GESTURE_CLOCKWISE) || (gesture == PAJ_GESTURE_ANTICLOCKWISE))
  {
    return 1U;
  }

  if ((app_paj_filter_enable == 0U) || (APP_PAJ_CENTER_FILTER_LEVEL == 0U))
  {
    return 1U;
  }

  raw0 = paj_raw_gesture0;
  raw1 = paj_raw_gesture1;
  expected_raw0 = App_PAJExpectedRaw0(gesture);

  app_paj_raw0_watch = raw0;
  app_paj_raw1_watch = raw1;
  app_paj_expected_raw0 = expected_raw0;
  app_paj_filter_level_watch = APP_PAJ_CENTER_FILTER_LEVEL;

  /* Only the four command gestures are allowed. */
  if (expected_raw0 == 0U)
  {
    app_paj_noncardinal_reject_count++;
    return 0U;
  }

  if (APP_PAJ_CENTER_FILTER_LEVEL >= 2U)
  {
    /* Strict mode: exact single raw flag only.  This shrinks the range strongly
       but can miss normal gestures, so it is not the recommended default. */
    if (raw1 != 0U)
    {
      app_paj_edge_reject_count++;
      return 0U;
    }

    if ((raw0 != 0U) && (raw0 != expected_raw0))
    {
      app_paj_ambiguous_reject_count++;
      return 0U;
    }

    return 1U;
  }

  /* Soft mode:
     - Keep decoded UP/DOWN/LEFT/RIGHT only.
     - Accept expected bit even if a perpendicular bit is also present.
     - Accept raw1 side flags because PAJ often raises raw1 during a valid front
       sweep; rejecting raw1 made the usable area too small.
     - Reject only obvious opposite-direction ambiguity. */
  if (expected_raw0 == APP_PAJ_RAW_RIGHT)
  {
    opposite_raw0 = APP_PAJ_RAW_LEFT;
  }
  else if (expected_raw0 == APP_PAJ_RAW_LEFT)
  {
    opposite_raw0 = APP_PAJ_RAW_RIGHT;
  }
  else if (expected_raw0 == APP_PAJ_RAW_UP)
  {
    opposite_raw0 = APP_PAJ_RAW_DOWN;
  }
  else
  {
    opposite_raw0 = APP_PAJ_RAW_UP;
  }

  if (raw0 != 0U)
  {
    if ((raw0 & expected_raw0) == 0U)
    {
      app_paj_ambiguous_reject_count++;
      return 0U;
    }

    if ((raw0 & opposite_raw0) != 0U)
    {
      app_paj_ambiguous_reject_count++;
      return 0U;
    }
  }

  if (raw1 != 0U)
  {
    app_paj_soft_accept_count++;
  }

  return 1U;
}


static uint8_t App_MGCIsBusyForPAJ(void)
{
  /*
     Do not use mgc_input_active here. On the actual board it may stay high
     after the hand leaves, which makes PAJ look frozen. Only the real stroke
     tracking states are treated as busy.
  */
  if ((mgc_stroke_state == MGC_STROKE_STATE_MOTION_SETTLE) ||
      (mgc_stroke_state == MGC_STROKE_STATE_TRACKING))
  {
    return 1U;
  }

  return 0U;
}


static void App_QueuePAJGesture(uint8_t gesture, uint32_t now_tick)
{
  app_paj_pending_valid = 1U;
  app_paj_pending_gesture = gesture;
  app_paj_pending_tick = now_tick;
  app_paj_defer_count++;
}


static void App_ProcessPendingPAJ(void)
{
  uint32_t now_tick;
  uint8_t gesture;

  if (app_paj_pending_valid == 0U)
  {
    return;
  }

  now_tick = HAL_GetTick();

  if ((App_MGCIsBusyForPAJ() != 0U) &&
      ((now_tick - app_paj_pending_tick) < APP_PAJ_DEFER_TIMEOUT_MS))
  {
    return;
  }

  gesture = app_paj_pending_gesture;
  app_paj_pending_valid = 0U;
  app_paj_pending_gesture = PAJ_GESTURE_NONE;
  app_paj_defer_apply_count++;

  App_ExecutePAJGesture(gesture, now_tick);
}


static void App_PAJScheduledTask(void)
{
  uint32_t now_tick;
  uint32_t period_ms;

  now_tick = HAL_GetTick();

  if (paj_ready == 0U)
  {
    app_paj_runtime_ready = 0U;

    /* Do not call the PAJ task every loop when the module is not ready.
       This prevents I2C3 timeout from dragging MGC3130 sampling. */
    if ((now_tick - app_paj_last_task_tick) < APP_PAJ_RECOVER_PERIOD_MS)
    {
      app_paj_skip_count++;
      return;
    }
  }
  else
  {
    app_paj_runtime_ready = 1U;
  }

  if (App_MGCIsBusyForPAJ() != 0U)
  {
    period_ms = APP_PAJ_TASK_PERIOD_ACTIVE_MS;
  }
  else
  {
    period_ms = APP_PAJ_TASK_PERIOD_IDLE_MS;
  }

  if ((now_tick - app_paj_last_task_tick) < period_ms)
  {
    app_paj_skip_count++;
    return;
  }

  app_paj_last_task_tick = now_tick;
  PAJ7620_Task();
  app_paj_task_count++;

  app_paj_last_i2c_error_count = paj_i2c_error_count;

  App_HandlePAJGesture();
}


static void App_HandlePAJGesture(void)
{
  uint8_t gesture;
  uint32_t now_tick;

  if (paj_event_seq == app_paj_event_seq_seen)
  {
    return;
  }

  app_paj_event_seq_seen = paj_event_seq;
  gesture = paj_last_gesture;
  app_paj_gesture = gesture;

  if (gesture == PAJ_GESTURE_NONE)
  {
    app_paj_ignore_count++;
    return;
  }

  if (App_PAJGestureIsCenterClean(gesture) == 0U)
  {
    app_paj_ignore_count++;
    return;
  }

  now_tick = HAL_GetTick();

  if ((now_tick - app_paj_last_accept_tick) < APP_PAJ_GESTURE_LOCK_MS)
  {
    /*
       UP/DOWN big-mode confirmation uses its own per-direction gap filter,
       so do not let the general PAJ gesture lock make two-swipe counting feel
       stuck.  LEFT/RIGHT still use the general lock to avoid rapid group
       toggling.
    */
    if ((gesture != PAJ_GESTURE_UP) && (gesture != PAJ_GESTURE_DOWN))
    {
      app_paj_ignore_count++;
      return;
    }
  }

  /*
     UP/DOWN is used for big-mode confirmation. Do NOT defer it while the
     MGC3130 hand is active, otherwise the pending queue keeps only one gesture
     and the two-count confirmation feels like it cannot slide.  Count vertical
     PAJ commands immediately; only actual mode application is still protected
     by the two-count rule.

     LEFT/RIGHT remains immediate for note-group or music selection.
  */
  App_ExecutePAJGesture(gesture, now_tick);
}



static uint8_t App_PAJCalcBigModeTarget(uint8_t gesture)
{
  uint8_t new_mode;

  if (gesture == PAJ_GESTURE_UP)
  {
    new_mode = (uint8_t)(app_big_mode + 1U);
    if (new_mode >= APP_BIG_MODE_COUNT)
    {
      new_mode = APP_BIG_MODE_NOTE;
    }

    return new_mode;
  }

  if (gesture == PAJ_GESTURE_DOWN)
  {
    if (app_big_mode == APP_BIG_MODE_NOTE)
    {
      return APP_BIG_MODE_GAME;
    }

    return (uint8_t)(app_big_mode - 1U);
  }

  return app_big_mode;
}


static void App_PAJBigModeConfirmReset(void)
{
  app_paj_big_confirm_pending = 0U;
  app_paj_big_confirm_gesture = PAJ_GESTURE_NONE;
  app_paj_big_confirm_target_mode = app_big_mode;
  app_paj_big_confirm_first_tick = 0U;
  app_paj_big_confirm_elapsed_ms = 0U;
  app_paj_big_confirm_up_count = 0U;
  app_paj_big_confirm_down_count = 0U;
  app_paj_big_confirm_window_start_tick = 0U;
  app_paj_big_confirm_last_up_tick = 0U;
  app_paj_big_confirm_last_down_tick = 0U;
  app_paj_big_confirm_winner_gesture = PAJ_GESTURE_NONE;
}


static void App_PAJBigModeConfirmCancel(void)
{
  if (app_paj_big_confirm_pending != 0U)
  {
    app_paj_big_confirm_cancel_count++;
  }

  App_PAJBigModeConfirmReset();
}


static uint8_t App_PAJBigModeConfirmPassed(uint8_t gesture, uint8_t target_mode, uint32_t now_tick)
{
  uint32_t elapsed_ms;
  uint32_t gap_ms;
  volatile uint8_t *target_count;
  volatile uint32_t *last_tick;

  if (APP_PAJ_BIG_MODE_CONFIRM_ENABLE == 0U)
  {
    return 1U;
  }

  app_paj_big_confirm_enable = APP_PAJ_BIG_MODE_CONFIRM_ENABLE;
  app_paj_old_mode = app_big_mode;
  app_paj_new_mode = target_mode;

  if ((gesture != PAJ_GESTURE_UP) && (gesture != PAJ_GESTURE_DOWN))
  {
    return 0U;
  }

  if (gesture == PAJ_GESTURE_UP)
  {
    target_count = &app_paj_big_confirm_up_count;
    last_tick = &app_paj_big_confirm_last_up_tick;
  }
  else
  {
    target_count = &app_paj_big_confirm_down_count;
    last_tick = &app_paj_big_confirm_last_down_tick;
  }

  if (app_paj_big_confirm_pending == 0U)
  {
    /* First valid vertical gesture: lock the intended big-mode direction. */
    app_paj_big_confirm_pending = 1U;
    app_paj_big_confirm_window_start_tick = now_tick;
    app_paj_big_confirm_first_tick = now_tick;
    app_paj_big_confirm_elapsed_ms = 0U;
    app_paj_big_confirm_gesture = gesture;
    app_paj_big_confirm_target_mode = target_mode;
    app_paj_big_confirm_up_count = 0U;
    app_paj_big_confirm_down_count = 0U;
    app_paj_big_confirm_last_up_tick = 0U;
    app_paj_big_confirm_last_down_tick = 0U;
    app_paj_big_confirm_first_count++;
  }
  else
  {
    elapsed_ms = now_tick - app_paj_big_confirm_window_start_tick;
    app_paj_big_confirm_elapsed_ms = elapsed_ms;

    if (elapsed_ms > APP_PAJ_BIG_MODE_CONFIRM_WINDOW_MS)
    {
      /* The old command expired. Start a new command with this gesture. */
      app_paj_big_confirm_timeout_count++;
      app_paj_big_confirm_up_count = 0U;
      app_paj_big_confirm_down_count = 0U;
      app_paj_big_confirm_window_start_tick = now_tick;
      app_paj_big_confirm_first_tick = now_tick;
      app_paj_big_confirm_elapsed_ms = 0U;
      app_paj_big_confirm_gesture = gesture;
      app_paj_big_confirm_target_mode = target_mode;
      app_paj_big_confirm_last_up_tick = 0U;
      app_paj_big_confirm_last_down_tick = 0U;
      app_paj_big_confirm_first_count++;
    }
    else if (gesture != app_paj_big_confirm_gesture)
    {
      /* Opposite vertical report inside the confirmation window is usually the
         hand returning to the start position. Ignore it instead of counting it
         as an opposite big-mode command. This is the key change for the actual
         demo movement: UP-return-UP or DOWN-return-DOWN. */
      if ((now_tick - app_paj_big_confirm_first_tick) <= APP_PAJ_BIG_MODE_RETURN_IGNORE_MS)
      {
        app_paj_big_confirm_return_ignore_count++;
        app_paj_last_accept_tick = now_tick;
        return 0U;
      }

      /* If the opposite direction appears much later, treat it as a new command
         rather than fighting the old locked direction. */
      app_paj_big_confirm_cancel_count++;
      app_paj_big_confirm_up_count = 0U;
      app_paj_big_confirm_down_count = 0U;
      app_paj_big_confirm_window_start_tick = now_tick;
      app_paj_big_confirm_first_tick = now_tick;
      app_paj_big_confirm_elapsed_ms = 0U;
      app_paj_big_confirm_gesture = gesture;
      app_paj_big_confirm_target_mode = target_mode;
      app_paj_big_confirm_last_up_tick = 0U;
      app_paj_big_confirm_last_down_tick = 0U;
      app_paj_big_confirm_first_count++;
    }
  }

  /* After direction lock, only count the locked direction. */
  if (gesture != app_paj_big_confirm_gesture)
  {
    app_paj_big_confirm_return_ignore_count++;
    app_paj_last_accept_tick = now_tick;
    return 0U;
  }

  if (*last_tick != 0U)
  {
    gap_ms = now_tick - (*last_tick);
    if (gap_ms < APP_PAJ_BIG_MODE_CONFIRM_MIN_GAP_MS)
    {
      app_paj_big_confirm_too_fast_count++;
      app_paj_big_confirm_gesture = gesture;
      app_paj_big_confirm_target_mode = target_mode;
      app_paj_last_accept_tick = now_tick;
      return 0U;
    }
  }

  *last_tick = now_tick;

  if (*target_count < 2U)
  {
    (*target_count)++;
    app_paj_big_confirm_same_dir_count++;
  }

  app_paj_big_confirm_gesture = gesture;
  app_paj_big_confirm_target_mode = target_mode;

  if (*target_count >= 2U)
  {
    App_PAJBigModeConfirmReset();
    app_paj_big_confirm_winner_gesture = gesture;
    app_paj_big_confirm_hit_count++;
    return 1U;
  }

  app_paj_last_accept_tick = now_tick;

  return 0U;
}


static void App_ExecutePAJGesture(uint8_t gesture, uint32_t now_tick)
{
  uint8_t old_mode;
  uint8_t new_mode;
  old_mode = app_big_mode;

  if ((gesture == PAJ_GESTURE_CLOCKWISE) || (gesture == PAJ_GESTURE_ANTICLOCKWISE))
  {
    if (app_big_mode == APP_BIG_MODE_GAME)
    {
      if (App_GameSwitchSongByPAJ(gesture) != 0U)
      {
        app_paj_music_switch_count++;
      }
      else
      {
        app_paj_ignore_count++;
      }
      app_paj_last_accept_tick = now_tick;
      OLED_UI_ShowPAJSlide(gesture, app_big_mode, app_big_mode, app_note_group, app_music_selected);
      return;
    }

    if ((app_big_mode == APP_BIG_MODE_NOTE) || (app_big_mode == APP_BIG_MODE_MUSIC))
    {
      App_AdjustScaleByPAJ(gesture);
      app_paj_last_accept_tick = now_tick;
      return;
    }

    app_scale_ignore_by_mode_count++;
    app_paj_ignore_count++;
    app_paj_last_accept_tick = now_tick;
    return;
  }

  if (gesture == PAJ_GESTURE_UP)
  {
    new_mode = App_PAJCalcBigModeTarget(gesture);

    if (App_PAJBigModeConfirmPassed(gesture, new_mode, now_tick) == 0U)
    {
      return;
    }

    app_paj_old_mode = old_mode;
    app_paj_new_mode = new_mode;
    App_ApplyBigModeCore(new_mode);
    app_paj_mode_switch_count++;
    app_paj_last_accept_tick = now_tick;
    OLED_UI_ShowPAJSlide(gesture, old_mode, app_big_mode, app_note_group, app_music_selected);
    return;
  }

  if (gesture == PAJ_GESTURE_DOWN)
  {
    new_mode = App_PAJCalcBigModeTarget(gesture);

    if (App_PAJBigModeConfirmPassed(gesture, new_mode, now_tick) == 0U)
    {
      return;
    }

    app_paj_old_mode = old_mode;
    app_paj_new_mode = new_mode;
    App_ApplyBigModeCore(new_mode);
    app_paj_mode_switch_count++;
    app_paj_last_accept_tick = now_tick;
    OLED_UI_ShowPAJSlide(gesture, old_mode, app_big_mode, app_note_group, app_music_selected);
    return;
  }

  if ((gesture == PAJ_GESTURE_LEFT) || (gesture == PAJ_GESTURE_RIGHT))
  {
    if (app_big_mode == APP_BIG_MODE_NOTE)
    {
      /* Mode 0 note-group selection is now a circular carousel.
         RIGHT: 1 -> 2 -> 1 -> ...
         LEFT : 1 -> 2 -> 1 -> ... in the opposite carousel direction.
         With only two groups the visible result is a toggle, but the logic is
         kept as a ring so it can be extended later. */
      App_CycleNoteGroupByPAJ(gesture);

      app_paj_note_group_switch_count++;
      app_paj_last_accept_tick = now_tick;
      OLED_UI_ShowPAJSlide(gesture, app_big_mode, app_big_mode, app_note_group, app_music_selected);
      return;
    }

    if (app_big_mode == APP_BIG_MODE_MUSIC)
    {
      if (App_MusicSwitchSDSongByPAJ(gesture) != 0U)
      {
        app_paj_music_switch_count++;
      }
      else
      {
        app_paj_ignore_count++;
      }
      app_paj_last_accept_tick = now_tick;
      OLED_UI_ShowPAJSlide(gesture, app_big_mode, app_big_mode, app_note_group, app_music_selected);
      return;
    }

    if (app_big_mode == APP_BIG_MODE_GAME)
    {
      App_GameAdjustDifficultyByPAJ(gesture);
      app_paj_last_accept_tick = now_tick;
      OLED_UI_ShowPAJSlide(gesture, app_big_mode, app_big_mode, app_note_group, app_music_selected);
      return;
    }

    app_paj_ignore_count++;
    app_paj_last_accept_tick = now_tick;
    OLED_UI_ShowPAJSlide(gesture, app_big_mode, app_big_mode, app_note_group, app_music_selected);
    return;
  }

  app_paj_ignore_count++;
}


static void App_PlayButtonGroupNote(uint8_t group)
{
  /*
     KEY1 / KEY2 are selection keys only now.
     Do not play a demo note, do not trigger the speaker, and do not trigger
     the note light effect here.
  */
  (void)group;

  app_button_note = 0U;
  app_button_note_ignored_by_mode_count++;
}


static void Button_Task(void)
{
  uint32_t now_tick;

  now_tick = HAL_GetTick();

  if ((now_tick - last_button_tick) < BUTTON_TASK_PERIOD_MS)
  {
    return;
  }

  last_button_tick = now_tick;

  Button_UpdateOne(&key0_button, now_tick);
  Button_UpdateOne(&key1_button, now_tick);
  Button_UpdateOne(&key2_button, now_tick);

  key0_pressed = key0_button.stable_pressed;
  key1_pressed = key1_button.stable_pressed;
  key2_pressed = key2_button.stable_pressed;

  key0_press_event = key0_button.press_event;
  key1_press_event = key1_button.press_event;
  key2_press_event = key2_button.press_event;

  if (key0_button.press_event != 0U)
  {
    key0_press_count++;
    App_CycleBigMode();
  }

  if (key1_button.press_event != 0U)
  {
    key1_press_count++;
    App_SetNoteGroup(APP_NOTE_GROUP_1);
    App_PlayButtonGroupNote(APP_NOTE_GROUP_1);
  }

  if (key2_button.press_event != 0U)
  {
    key2_press_count++;
    App_SetNoteGroup(APP_NOTE_GROUP_2);
    App_PlayButtonGroupNote(APP_NOTE_GROUP_2);
  }

  /*
     KEY1 / KEY2 are hold-to-select:
       hold KEY1 -> Do Re Mi Fa
       hold KEY2 -> Sol La Si High-Do
       release both -> keep last selected group
     If KEY1 and KEY2 are pressed together, KEY2 has priority.
  */
  if (key2_button.stable_pressed != 0U)
  {
    App_SetNoteGroup(APP_NOTE_GROUP_2);
  }
  else if (key1_button.stable_pressed != 0U)
  {
    App_SetNoteGroup(APP_NOTE_GROUP_1);
  }
}


static uint8_t App_MapStrokeDirToNote(uint8_t dir)
{
  if (app_note_group == APP_NOTE_GROUP_2)
  {
    switch (dir)
    {
      case MGC3130_WORK_MODE_RIGHT:
        return 67U;  /* G4 = Sol */

      case MGC3130_WORK_MODE_LEFT:
        return 69U;  /* A4 = La */

      case MGC3130_WORK_MODE_UP:
        return 71U;  /* B4 = Si */

      case MGC3130_WORK_MODE_DOWN:
        return 72U;  /* C5 = High Do */

      default:
        return 0U;
    }
  }

  switch (dir)
  {
    case MGC3130_WORK_MODE_RIGHT:
      return 60U;    /* C4 = Do */

    case MGC3130_WORK_MODE_LEFT:
      return 62U;    /* D4 = Re */

    case MGC3130_WORK_MODE_UP:
      return 64U;    /* E4 = Mi */

    case MGC3130_WORK_MODE_DOWN:
      return 65U;    /* F4 = Fa */

    default:
      return 0U;
  }
}


/* ===================== MGC3130 app update ===================== */

static void App_UpdateNoteFromMGC(void)
{
  if (mgc_note_event_seq != app_note_event_seq_seen)
  {
    app_note_event_seq_seen = mgc_note_event_seq;

    app_note_valid = mgc_note_valid;
    app_note_index = mgc_note_index;
    app_note_freq = mgc_note_freq;
    app_note_changed = mgc_note_changed_flag;

    if (mgc_note_valid)
    {
      app_note_update_count++;
    }

    MGC3130_ClearNoteChangedFlag();
  }
  else
  {
    app_note_valid = mgc_note_valid;
    app_note_index = mgc_note_index;
    app_note_freq = mgc_note_freq;
    app_note_changed = mgc_note_changed_flag;
  }
}


static void App_UpdateInputFromMGC(void)
{
  app_mgc_input_active = mgc_input_active;
  app_mgc_input_event = mgc_input_event;
  app_mgc_input_changed = mgc_input_changed_flag;
  app_mgc_input_lost_ms = mgc_input_lost_ms;

  if (mgc_input_event_seq != app_mgc_input_event_seq_seen)
  {
    app_mgc_input_event_seq_seen = mgc_input_event_seq;

    if (mgc_input_event == MGC3130_INPUT_EVENT_ENTER)
    {
      app_mgc_input_on_count++;
    }
    else if (mgc_input_event == MGC3130_INPUT_EVENT_LEAVE)
    {
      app_mgc_input_off_count++;
    }

    MGC3130_ClearInputChangedFlag();
  }
}


static void App_UpdateBlockFromMGC(void)
{
  app_mgc_block_id = mgc_block_id;
  app_mgc_block_x_index = mgc_block_x_index;
  app_mgc_block_y_index = mgc_block_y_index;
  app_mgc_block_candidate = mgc_block_candidate_watch;
  app_mgc_block_changed = mgc_block_changed_flag;
  app_mgc_block_from_id = mgc_block_from_id;
  app_mgc_block_to_id = mgc_block_to_id;
  app_mgc_block_dir_value = mgc_block_direction;

  if (mgc_block_event_seq != app_mgc_block_event_seq_seen)
  {
    app_mgc_block_event_seq_seen = mgc_block_event_seq;
    app_mgc_block_change_count++;
    MGC3130_ClearBlockChangedFlag();
  }
}


static void App_UpdateWorkModeFromMGC(void)
{
  app_mgc_work_mode = mgc_work_mode;
  app_mgc_work_mode_changed = mgc_work_mode_changed_flag;
  app_mgc_work_dx = mgc_work_dx;
  app_mgc_work_dy = mgc_work_dy;
  app_mgc_work_from_x = mgc_work_from_x;
  app_mgc_work_from_y = mgc_work_from_y;
  app_mgc_work_to_x = mgc_work_to_x;
  app_mgc_work_to_y = mgc_work_to_y;

  if (mgc_work_mode_event_seq != app_mgc_work_mode_event_seq_seen)
  {
    app_mgc_work_mode_event_seq_seen = mgc_work_mode_event_seq;
    app_mgc_work_mode_change_count++;
    MGC3130_ClearWorkModeChangedFlag();
  }
}


static void App_UpdateStrokeFromMGC(void)
{
  if (mgc_stroke_event_seq != app_stroke_event_seq_seen)
  {
    app_stroke_event_seq_seen = mgc_stroke_event_seq;

    app_stroke_dir = mgc_stroke_last_dir;
    app_stroke_note = mgc_stroke_note;
    app_stroke_velocity = mgc_stroke_velocity;
  }
  else
  {
    app_stroke_dir = mgc_stroke_last_dir;
    app_stroke_note = mgc_stroke_note;
    app_stroke_velocity = mgc_stroke_velocity;
  }
}


static void App_HandleStrokeToSynth(void)
{
  uint8_t mapped_note;
  uint8_t velocity;

  /*
     Mode 0 uses the old rule-based MGC3130 stroke event again.
     Sound is triggered by mgc_stroke_event_seq, not by ai_rt_event_seq.
     This gives lower latency and a more responsive feel than waiting for the
     AI runtime to finish a complete gesture.
  */
  if (app_big_mode != APP_BIG_MODE_NOTE)
  {
    app_rule_note_event_seq_seen = mgc_stroke_event_seq;
    app_ai_note_event_seq_seen = ai_rt_event_seq;
    app_mapped_note = 0U;
    return;
  }

  if (mgc_stroke_event_seq == app_rule_note_event_seq_seen)
  {
    return;
  }

  app_rule_note_event_seq_seen = mgc_stroke_event_seq;

  app_stroke_dir = mgc_stroke_last_dir;

  if ((app_stroke_dir < MGC3130_WORK_MODE_UP) ||
      (app_stroke_dir > MGC3130_WORK_MODE_LEFT))
  {
    app_mapped_note = 0U;
    app_stroke_no_note_count++;
    return;
  }

  velocity = mgc_stroke_velocity;
  /* Keep low velocities instead of replacing them with the fixed default.
     This makes hand speed map to audible loud/soft difference. */
  if (velocity < 25U)
  {
    velocity = 25U;
  }
  if (velocity > 127U)
  {
    velocity = 127U;
  }

  app_stroke_velocity = velocity;
  app_mapped_velocity = velocity;

  mapped_note = App_MapStrokeDirToNote(app_stroke_dir);
  mapped_note = App_ApplyScaleToNote(mapped_note);
  app_stroke_note = mapped_note;
  app_mapped_note = mapped_note;

  if (mapped_note != 0U)
  {
    Synth_PlayNoteTimed(mapped_note, velocity);
    LightRGB_Mode0Note(mapped_note, velocity);
    app_stroke_play_count++;
    app_rule_note_trigger_count++;
  }
  else
  {
    app_stroke_no_note_count++;
  }
}


static void MGC3130_Task(void)
{
  mgc_loop_count++;

  mgc_read_status = MGC3130_ReadFull(&mgc_data);

  if (mgc_read_status == MGC3130_OK)
  {
    mgc_ok_count++;

    mgc_x = mgc_data.x;
    mgc_y = mgc_data.y;
    mgc_z = mgc_data.z;

    mgc_dir = mgc_data.direction;
    mgc_dir_value = (uint8_t)mgc_dir;

    app_mgc_fresh = mgc_data.fresh;
    app_mgc_in_zone = mgc_data.in_zone;

    app_mgc_smooth_x = mgc_data.smooth_x;
    app_mgc_smooth_y = mgc_data.smooth_y;
    app_mgc_smooth_z = mgc_data.smooth_z;

    App_UpdateBlockFromMGC();
    App_UpdateWorkModeFromMGC();
    App_UpdateNoteFromMGC();
    App_UpdateInputFromMGC();
    App_UpdateStrokeFromMGC();
  }
  else if (mgc_read_status == MGC3130_NO_DATA)
  {
    mgc_no_data_count++;

    App_UpdateBlockFromMGC();
    App_UpdateWorkModeFromMGC();
    App_UpdateNoteFromMGC();
    App_UpdateInputFromMGC();
    App_UpdateStrokeFromMGC();
  }
  else
  {
    mgc_error_count++;

    App_UpdateBlockFromMGC();
    App_UpdateWorkModeFromMGC();
    App_UpdateInputFromMGC();
    App_UpdateStrokeFromMGC();
  }
}


static void MGC3130_BootWarmup(void)
{
  uint32_t i;

  for (i = 0; i < MGC_BOOT_READ_COUNT; i++)
  {
    MGC3130_Task();
    mgc_boot_read_count++;
    HAL_Delay(MGC_BOOT_READ_DELAY_MS);
  }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_I2C1_Init();
  MX_USART3_UART_Init();
  MX_USART1_UART_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM5_Init();
  MX_TIM8_Init();
  MX_SPI1_Init();
  MX_SPI2_Init();
  MX_I2C3_Init();
  MX_SDMMC1_SD_Init();
  MX_FATFS_Init();
  /* USER CODE BEGIN 2 */

  HAL_Delay(100U);
  paj_init_status = PAJ7620_Init();
  app_paj_event_seq_seen = paj_event_seq;
  app_paj_runtime_ready = paj_ready;
  app_paj_last_task_tick = HAL_GetTick();
  app_paj_last_i2c_error_count = paj_i2c_error_count;

  LightRGB_Init();
  LightRGB_SetBrightness(100U);
  LightRGB_SetAppMode(app_big_mode);
  LightRGB_TestOnce();
  OLED_UI_Init();
  App_UpdateRecommendedScale();

  /* SD card read verification: non-periodic, runs only once at boot.
     It does not change MGC/PAJ/OLED/MIDI/lamp logic.
     Check app_sd_* variables in Watch. */
  AppSD_TestOnce();
  App_MusicLoadFromSD();

  MIDI_SetChannelVolume(SYNTH_MASTER_VOLUME);
  HAL_Delay(20);

  MIDI_SetInstrument(SYNTH_MIDI_CHANNEL, SYNTH_PROGRAM_PIANO);
  HAL_Delay(20);

  Synth_BootTest();

  mgc_init_status = MGC3130_Init();

  app_note_event_seq_seen = mgc_note_event_seq;
  app_mgc_input_event_seq_seen = mgc_input_event_seq;
  app_mgc_block_event_seq_seen = mgc_block_event_seq;
  app_mgc_work_mode_event_seq_seen = mgc_work_mode_event_seq;
  app_stroke_event_seq_seen = mgc_stroke_event_seq;
  app_rule_note_event_seq_seen = mgc_stroke_event_seq;
  app_rule_music_event_seq_seen = mgc_stroke_event_seq;

  MGC3130_BootWarmup();

  /* AI gesture runtime uses the same preprocessed MGC coordinate stream. */
  AI_GestureRuntime_Init();
  app_ai_note_event_seq_seen = ai_rt_event_seq;
  app_ai_music_event_seq_seen = ai_rt_event_seq;

  key0_button.raw_pressed = Button_ReadPressed(key0_button.port, key0_button.pin);
  key0_button.stable_pressed = key0_button.raw_pressed;
  key1_button.raw_pressed = Button_ReadPressed(key1_button.port, key1_button.pin);
  key1_button.stable_pressed = key1_button.raw_pressed;
  key2_button.raw_pressed = Button_ReadPressed(key2_button.port, key2_button.pin);
  key2_button.stable_pressed = key2_button.raw_pressed;

  /* Camera disabled: visual module is removed from this button-control version. */

  App_UpdateInputFromMGC();
  App_UpdateBlockFromMGC();
  App_UpdateWorkModeFromMGC();
  App_UpdateNoteFromMGC();
  App_UpdateStrokeFromMGC();

  app_stroke_event_seq_seen = mgc_stroke_event_seq;
  app_rule_note_event_seq_seen = mgc_stroke_event_seq;
  app_rule_music_event_seq_seen = mgc_stroke_event_seq;
  app_ai_note_event_seq_seen = ai_rt_event_seq;
  app_ai_music_event_seq_seen = ai_rt_event_seq;
  App_MusicReset();
  App_SelectMusic(app_music_selected);
  App_GameReset();
  app_big_mode = APP_BIG_MODE_NOTE;
  LightRGB_SetAppMode(app_big_mode);
  App_SetNoteGroup(app_note_group);

  last_mgc_tick = HAL_GetTick();
  last_button_tick = HAL_GetTick();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if ((HAL_GetTick() - last_mgc_tick) >= MGC_READ_PERIOD_MS)
    {
      last_mgc_tick = HAL_GetTick();

      MGC3130_Task();
      /* Old-rule version: AI runtime is not used as the sound trigger. */
      /* AI_GestureRuntime_Task(); */
      App_HandleMusicGesture();
      App_HandleStrokeToSynth();
      App_GameTask();
    }

    App_ProcessPendingPAJ();
    App_PAJScheduledTask();

    Button_Task();

    LightRGB_EffectTask();

    /* Service NoteOff before OLED. OLED is software-I2C; never let display
       animation take priority over the MIDI timing path. */
    Synth_Task();

    if (App_AudioPriorityActive() == 0U)
    {
      App_GameUpdateOledInfo();
      OLED_UI_Task(app_big_mode,
                   synth_last_note,
                   app_note_group,
                   (app_big_mode == APP_BIG_MODE_MUSIC) ? app_music_expected_dir : app_stroke_dir,
                   app_music_current_note,
                   (uint8_t)(app_music_note_index + 1U),
                   app_music_selected,
                   app_game_score);
    }
    else
    {
      app_oled_audio_skip_count++;
    }

    //Camera_Task();

    Synth_Task();
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 10;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 3;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOMEDIUM;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */