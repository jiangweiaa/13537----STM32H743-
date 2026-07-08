#include "light_RGB.h"
#include "spi.h"
#include "tim.h"
#include <string.h>

/*
 * 7-port XGB-2812 / WS2812 driver with high-contrast presentation effects.
 *
 * Hardware port order:
 *   [0] PA7  / SPI1_MOSI
 *   [1] PC1  / SPI2_MOSI
 *   [2] PE9  / TIM1_CH1
 *   [3] PA0  / TIM2_CH1
 *   [4] PA6  / TIM3_CH1
 *   [5] PH10 / TIM5_CH1
 *   [6] PC6  / TIM8_CH1
 *
 * Actual physical order measured by user:
 *   physical 1 -> PA0  / TIM2_CH1
 *   physical 2 -> PH10 / TIM5_CH1
 *   physical 3 -> PE9  / TIM1_CH1
 *   physical 4 -> PA6  / TIM3_CH1
 *   physical 5 -> PC6  / TIM8_CH1
 *   physical 6 -> PA7  / SPI1_MOSI
 *   physical 7 -> PC1  / SPI2_MOSI
 *
 * Mode 0:
 *   MIDI Do/Re/Mi/Fa/Sol/La/Si correspond to physical 1..7.
 *   Active note shows a sequential liquid VU bar. Each trigger starts from a
 *   random already-lit length of 0..7 LEDs, then rises to a random target of
 *   9..14 LEDs, holds briefly, and falls one LED at a time. The lengths are
 *   show-oriented and do not depend on MGC timing.
 *
 * Mode 1:
 *   Melody mode keeps a low, stable background after entering the mode. It does
 *   not pre-light the NEXT note and does not shake automatically. Only after
 *   LightRGB_Mode1Music() is called by a valid hand gesture will the selected
 *   note strip rise one LED at a time, hold briefly, and fall one LED at a time.
 *
 * Mode 2:
 *   Do/Re/Mi/Fa rhythm demo. Target mapping follows mode 0 group 1:
 *     Do = RIGHT -> physical 1, Re = LEFT -> physical 2,
 *     Mi = UP -> physical 3, Fa = DOWN -> physical 4.
 *
 * LED order: GRB, MSB first.
 */

#define LIGHT_RGB_PORT_COUNT            7U

#define LIGHT_RGB_PORT_SPI1             0U
#define LIGHT_RGB_PORT_SPI2             1U
#define LIGHT_RGB_PORT_TIM1             2U
#define LIGHT_RGB_PORT_TIM2             3U
#define LIGHT_RGB_PORT_TIM3             4U
#define LIGHT_RGB_PORT_TIM5             5U
#define LIGHT_RGB_PORT_TIM8             6U

#define LIGHT_RGB_SPI_SIG_1             0xF8U
#define LIGHT_RGB_SPI_SIG_0             0xE0U
#define LIGHT_RGB_SPI_RESET_LEAD_BYTES  120U
#define LIGHT_RGB_SPI_RESET_TAIL_BYTES  220U
#define LIGHT_RGB_SPI_TX_LEN            (LIGHT_RGB_SPI_RESET_LEAD_BYTES + (LIGHT_RGB_LED_COUNT * 24U) + LIGHT_RGB_SPI_RESET_TAIL_BYTES)

#define LIGHT_RGB_TIM_RESET_LEAD_SLOTS  80U
#define LIGHT_RGB_TIM_RESET_TAIL_SLOTS  160U
#define LIGHT_RGB_TIM_PWM_LEN           (LIGHT_RGB_TIM_RESET_LEAD_SLOTS + (LIGHT_RGB_LED_COUNT * 24U) + LIGHT_RGB_TIM_RESET_TAIL_SLOTS)

/* For ARR = 79, one PWM bit is 1.25us at 800kHz. */
#define LIGHT_RGB_TIM_CCR_0             26U
#define LIGHT_RGB_TIM_CCR_1             51U
#define LIGHT_RGB_TIM_CCR_RESET         0U

#define LIGHT_RGB_EFFECT_PERIOD_MS      25U
#define LIGHT_RGB_TEST_PERIOD_MS        1000U

/* 1: each physical light strip keeps a fixed color; effects only change brightness/progress.
 * 0: restore the old rainbow/liquid color effects.
 */
#define LIGHT_RGB_FIXED_STRIP_COLOR_DEFAULT  1U

#define LIGHT_RGB_TIM_MASK_1            0x01U
#define LIGHT_RGB_TIM_MASK_2            0x02U
#define LIGHT_RGB_TIM_MASK_3            0x04U
#define LIGHT_RGB_TIM_MASK_5            0x08U
#define LIGHT_RGB_TIM_MASK_8            0x10U

#define LIGHT_RGB_APP_MODE_NOTE         0U
#define LIGHT_RGB_APP_MODE_MUSIC        1U
#define LIGHT_RGB_APP_MODE_GAME         2U

#define LIGHT_RGB_GAME_STATE_READY      0U
#define LIGHT_RGB_GAME_STATE_FLYING     1U
#define LIGHT_RGB_GAME_STATE_JUDGE      2U
#define LIGHT_RGB_GAME_STATE_RESULT     3U

#define LIGHT_RGB_GAME_RESULT_NONE      0U
#define LIGHT_RGB_GAME_RESULT_PERFECT   1U
#define LIGHT_RGB_GAME_RESULT_GOOD      2U
#define LIGHT_RGB_GAME_RESULT_MISS      3U
#define LIGHT_RGB_GAME_RESULT_WRONG     4U

volatile uint32_t light_rgb_initialized = 0U;
volatile uint32_t light_rgb_show_count = 0U;
volatile uint32_t light_rgb_busy_skip_count = 0U;

volatile uint32_t light_rgb_spi1_show_count = 0U;
volatile uint32_t light_rgb_spi2_show_count = 0U;
volatile uint32_t light_rgb_spi1_error_count = 0U;
volatile uint32_t light_rgb_spi2_error_count = 0U;
volatile uint32_t light_rgb_spi1_last_hal_status = 0U;
volatile uint32_t light_rgb_spi2_last_hal_status = 0U;

volatile uint32_t light_rgb_tim1_show_count = 0U;
volatile uint32_t light_rgb_tim2_show_count = 0U;
volatile uint32_t light_rgb_tim3_show_count = 0U;
volatile uint32_t light_rgb_tim5_show_count = 0U;
volatile uint32_t light_rgb_tim8_show_count = 0U;
volatile uint32_t light_rgb_tim_error_count = 0U;
volatile uint32_t light_rgb_tim_busy_mask = 0U;
volatile uint32_t light_rgb_tim_last_hal_status = 0U;
volatile uint32_t light_rgb_tim2_last_hal_status = 0U;
volatile uint32_t light_rgb_tim5_last_hal_status = 0U;

volatile uint32_t light_rgb_test_step = 0U;
volatile uint32_t light_rgb_color_phase = 0U;
volatile uint8_t  light_rgb_fixed_strip_color_mode = LIGHT_RGB_FIXED_STRIP_COLOR_DEFAULT;

/* Dynamic-effect brightness tuning.
 * This version separates background and target contrast:
 *   - background uses true low scale and is allowed to stay very dark;
 *   - target/comet/liquid head is forced to peak brightness.
 * Do not raise light_rgb_min_effect_scale unless you intentionally want the background brighter.
 */
volatile uint8_t  light_rgb_effect_boost_percent = 0U;
volatile uint8_t  light_rgb_min_effect_scale = 0U;
volatile uint8_t  light_rgb_liquid_wave_strength = 108U;
volatile uint8_t  light_rgb_game_target_contrast = 255U;
volatile uint8_t  light_rgb_background_breath = 6U;
volatile uint8_t  light_rgb_flow_highlight_min = 255U;
volatile uint8_t  light_rgb_flow_white_core = 190U;

/* Physical strip color order. Modify this array to tune visual order.
 * Index 0..6 means physical strip 1..7.
 * Value: 0=Red, 1=Green, 2=Blue, 3=Yellow, 4=Purple, 5=Cyan, 6=White.
 */
volatile uint8_t light_rgb_physical_color_order[7U] =
{
    6U,  /* physical 1: PA0  -> White  */
    5U,  /* physical 2: PH10 -> Cyan   */
    4U,  /* physical 3: PE9  -> Purple */
    3U,  /* physical 4: PA6  -> Yellow */
    2U,  /* physical 5: PC6  -> Blue   */
    1U,  /* physical 6: PA7  -> Green  */
    0U   /* physical 7: PC1  -> Red    */
};

volatile uint8_t  light_rgb_app_mode = 0U;
volatile uint8_t  light_rgb_active_note = 0U;
volatile uint8_t  light_rgb_active_lane = 0U;
volatile uint8_t  light_rgb_active_velocity = 0U;
volatile uint8_t  light_rgb_active_fill_count = 0U;

/* Mode-0 sequential VU animation.
 * phase: 0=idle, 1=rise one-by-one, 2=short hold, 3=fall one-by-one.
 * The public *_target value is still the target note length; *_current is what is rendered now.
 */
volatile uint8_t  light_rgb_mode0_anim_enable = 1U;
volatile uint8_t  light_rgb_mode0_anim_phase = 0U;
volatile uint8_t  light_rgb_mode0_anim_fill_current = 0U;
volatile uint8_t  light_rgb_mode0_anim_fill_target = 0U;
volatile uint8_t  light_rgb_mode0_anim_hold_count = 0U;
volatile uint8_t  light_rgb_mode0_anim_hold_frames = 1U;
volatile uint8_t  light_rgb_mode0_anim_rise_step = 2U;  /* faster running: +2 LEDs per frame */
volatile uint8_t  light_rgb_mode0_anim_fall_step = 2U;  /* faster running: -2 LEDs per frame */

/* Mode-0 show-oriented random control.
 * This deliberately does NOT depend on note trigger interval or MGC reading speed.
 * It uses random fill length + fast one-by-one animation for better presentation.
 */
volatile uint8_t  light_rgb_mode0_random_fill_enable = 1U;
volatile uint8_t  light_rgb_mode0_fill_min = 9U;
volatile uint8_t  light_rgb_mode0_fill_max = 14U;
volatile uint8_t  light_rgb_mode0_fill_jitter = 0U;
volatile uint8_t  light_rgb_mode0_effect_period_ms = 20U;
volatile uint8_t  light_rgb_mode0_speed_level = 3U;  /* now means random visual speed, not gesture speed */
volatile uint8_t  light_rgb_mode0_last_fill = 0U;
volatile uint16_t light_rgb_mode0_note_interval_ms = 0U;  /* kept for Watch compatibility; no longer used */
volatile uint32_t light_rgb_mode0_last_note_tick = 0U;    /* kept for Watch compatibility; no longer used */
volatile uint8_t  light_rgb_mode0_rng_seed = 0xA7U;

/* Random start-fill control shared by Mode 0 and Mode 1 trigger animations.
 * Each new note may begin with 0..7 LEDs already lit, then continue rising
 * toward the 9..14 target. This makes the animation less mechanical on stage.
 */
volatile uint8_t  light_rgb_anim_start_random_enable = 1U;
volatile uint8_t  light_rgb_anim_start_fill_min = 0U;
volatile uint8_t  light_rgb_anim_start_fill_max = 7U;
volatile uint8_t  light_rgb_anim_last_start_fill = 0U;

/* Mode-1 trigger-only animation.
 * Music mode must not light or shake automatically when the mode is entered.
 * A strip moves only after LightRGB_Mode1Music() is called by the main logic.
 * phase: 0=idle/dark, 1=rise, 2=hold, 3=fall.
 */
volatile uint8_t  light_rgb_mode1_anim_enable = 1U;
volatile uint8_t  light_rgb_mode1_anim_phase = 0U;
volatile uint8_t  light_rgb_mode1_anim_fill_current = 0U;
volatile uint8_t  light_rgb_mode1_anim_fill_target = 0U;
volatile uint8_t  light_rgb_mode1_anim_hold_count = 0U;
volatile uint8_t  light_rgb_mode1_anim_hold_frames = 1U;
volatile uint8_t  light_rgb_mode1_anim_rise_step = 2U;  /* faster running: +2 LEDs per frame */
volatile uint8_t  light_rgb_mode1_anim_fall_step = 2U;  /* faster running: -2 LEDs per frame */
volatile uint8_t  light_rgb_mode1_idle_dark = 0U;  /* legacy switch: 0=keep background, 1=all dark */
volatile uint8_t  light_rgb_mode1_background_enable = 1U;
volatile uint8_t  light_rgb_mode1_background_scale = 6U;
volatile uint8_t  light_rgb_mode1_background_breath_enable = 0U;
/* Mode-1 background flowing rainbow. This only affects the idle/background layer;
 * the target note strip still moves only after LightRGB_Mode1Music() is called.
 */
volatile uint8_t  light_rgb_mode1_background_flow_enable = 1U;
volatile uint8_t  light_rgb_mode1_background_flow_speed = 9U;
volatile uint8_t  light_rgb_mode1_background_rainbow_scale = 55U;
volatile uint8_t  light_rgb_mode1_effect_period_ms = 20U;
volatile uint8_t  light_rgb_mode1_last_fill = 0U;

volatile uint8_t  light_rgb_note_group = 1U;
volatile uint8_t  light_rgb_music_note = 0U;
volatile uint8_t  light_rgb_music_index = 0U;
volatile uint32_t light_rgb_mode0_note_count = 0U;
volatile uint32_t light_rgb_mode1_note_count = 0U;
volatile uint32_t light_rgb_effect_frame_count = 0U;

volatile uint8_t  light_rgb_game_target_dir = 0U;
volatile uint8_t  light_rgb_game_state = LIGHT_RGB_GAME_STATE_READY;
volatile uint8_t  light_rgb_game_result = LIGHT_RGB_GAME_RESULT_NONE;
volatile uint8_t  light_rgb_game_progress = 0U;
volatile uint8_t  light_rgb_game_combo = 0U;
volatile uint32_t light_rgb_mode2_update_count = 0U;

static uint8_t light_rgb_brightness = LIGHT_RGB_DEFAULT_BRIGHTNESS;

/* port, led, RGB */
static uint8_t light_rgb_pixels[LIGHT_RGB_PORT_COUNT][LIGHT_RGB_LED_COUNT][3];

static uint8_t  light_rgb_spi1_buf[LIGHT_RGB_SPI_TX_LEN];
static uint8_t  light_rgb_spi2_buf[LIGHT_RGB_SPI_TX_LEN];

static uint16_t light_rgb_tim1_buf[LIGHT_RGB_TIM_PWM_LEN];
static uint32_t light_rgb_tim2_buf[LIGHT_RGB_TIM_PWM_LEN];
static uint16_t light_rgb_tim3_buf[LIGHT_RGB_TIM_PWM_LEN];
static uint32_t light_rgb_tim5_buf[LIGHT_RGB_TIM_PWM_LEN];
static uint16_t light_rgb_tim8_buf[LIGHT_RGB_TIM_PWM_LEN];

static uint32_t light_rgb_last_effect_tick = 0U;
static uint32_t light_rgb_last_test_tick = 0U;
static uint8_t light_rgb_phase = 0U;
static uint8_t light_rgb_mode0_energy = 0U;
static uint8_t light_rgb_mode1_pulse = 80U;
static uint8_t light_rgb_mode2_pulse = 0U;

static const uint8_t light_rgb_order_colors[7U][3] =
{
    {255U,   0U,   0U},   /* 0: red */
    {  0U, 255U,   0U},   /* 1: green */
    {  0U,   0U, 255U},   /* 2: blue */
    {255U, 255U,   0U},   /* 3: yellow */
    {255U,   0U, 255U},   /* 4: purple */
    {  0U, 255U, 255U},   /* 5: cyan */
    {255U, 255U, 255U}    /* 6: white */
};

/* Physical order measured by the user. */
static const uint8_t light_rgb_physical_to_port[7U] =
{
    LIGHT_RGB_PORT_TIM2,   /* physical 1: PA0  */
    LIGHT_RGB_PORT_TIM5,   /* physical 2: PH10 */
    LIGHT_RGB_PORT_TIM1,   /* physical 3: PE9  */
    LIGHT_RGB_PORT_TIM3,   /* physical 4: PA6  */
    LIGHT_RGB_PORT_TIM8,   /* physical 5: PC6  */
    LIGHT_RGB_PORT_SPI1,   /* physical 6: PA7  */
    LIGHT_RGB_PORT_SPI2    /* physical 7: PC1  */
};

static void LightRGB_GetFixedLaneColor(uint8_t physical_lane, uint8_t *r, uint8_t *g, uint8_t *b)
{
    uint8_t color_index;

    if (physical_lane >= 7U)
    {
        physical_lane = 0U;
    }

    color_index = light_rgb_physical_color_order[physical_lane];
    if (color_index >= 7U)
    {
        color_index = (uint8_t)(color_index % 7U);
    }

    *r = light_rgb_order_colors[color_index][0];
    *g = light_rgb_order_colors[color_index][1];
    *b = light_rgb_order_colors[color_index][2];
}

static uint8_t LightRGB_Scale(uint8_t value)
{
    uint16_t v = (uint16_t)value * (uint16_t)light_rgb_brightness;
    v = (uint16_t)((v + 127U) / 255U);
    if ((value > 0U) && (light_rgb_brightness > 0U) && (v == 0U))
    {
        v = 1U;
    }
    return (uint8_t)v;
}

static uint8_t LightRGB_Mul8(uint8_t value, uint8_t scale)
{
    uint16_t v;

    if ((value == 0U) || (scale == 0U))
    {
        return 0U;
    }

    /* Important: background must be allowed to stay dark.
     * The previous version forced a minimum scale and boosted every effect,
     * which raised the background too much and killed target contrast.
     */
    v = ((uint16_t)value * (uint16_t)scale + 127U) / 255U;
    if (v > 255U)
    {
        v = 255U;
    }
    return (uint8_t)v;
}

static uint8_t LightRGB_Tri8(uint8_t x)
{
    uint8_t v = (uint8_t)(x & 0x7FU);
    if ((x & 0x80U) != 0U)
    {
        v = (uint8_t)(127U - v);
    }
    return (uint8_t)(v << 1U);
}

static void LightRGB_Wheel(uint8_t pos, uint8_t *r, uint8_t *g, uint8_t *b)
{
    pos = (uint8_t)(255U - pos);

    if (pos < 85U)
    {
        *r = (uint8_t)(255U - pos * 3U);
        *g = 0U;
        *b = (uint8_t)(pos * 3U);
    }
    else if (pos < 170U)
    {
        pos = (uint8_t)(pos - 85U);
        *r = 0U;
        *g = (uint8_t)(pos * 3U);
        *b = (uint8_t)(255U - pos * 3U);
    }
    else
    {
        pos = (uint8_t)(pos - 170U);
        *r = (uint8_t)(pos * 3U);
        *g = (uint8_t)(255U - pos * 3U);
        *b = 0U;
    }
}

static void LightRGB_SetPortPixel(uint8_t port, uint16_t index, uint8_t r, uint8_t g, uint8_t b)
{
    if ((port >= LIGHT_RGB_PORT_COUNT) || (index >= LIGHT_RGB_LED_COUNT))
    {
        return;
    }

    light_rgb_pixels[port][index][0] = r;
    light_rgb_pixels[port][index][1] = g;
    light_rgb_pixels[port][index][2] = b;
}

void LightRGB_SetPortAll(uint8_t port, uint8_t r, uint8_t g, uint8_t b)
{
    if (port >= LIGHT_RGB_PORT_COUNT)
    {
        return;
    }

    for (uint16_t i = 0U; i < LIGHT_RGB_LED_COUNT; i++)
    {
        LightRGB_SetPortPixel(port, i, r, g, b);
    }
}

static void LightRGB_BuildSpiBuffer(uint8_t port, uint8_t *buf)
{
    uint32_t out = 0U;

    while (out < LIGHT_RGB_SPI_RESET_LEAD_BYTES)
    {
        buf[out++] = 0x00U;
    }

    for (uint16_t i = 0U; i < LIGHT_RGB_LED_COUNT; i++)
    {
        uint8_t r = LightRGB_Scale(light_rgb_pixels[port][i][0]);
        uint8_t g = LightRGB_Scale(light_rgb_pixels[port][i][1]);
        uint8_t b = LightRGB_Scale(light_rgb_pixels[port][i][2]);
        uint8_t grb[3] = { g, r, b };

        for (uint8_t c = 0U; c < 3U; c++)
        {
            for (int8_t bit = 7; bit >= 0; bit--)
            {
                buf[out++] = ((grb[c] & (uint8_t)(1U << bit)) != 0U) ?
                             LIGHT_RGB_SPI_SIG_1 : LIGHT_RGB_SPI_SIG_0;
            }
        }
    }

    while (out < LIGHT_RGB_SPI_TX_LEN)
    {
        buf[out++] = 0x00U;
    }
}

static void LightRGB_BuildTimBuffer16(uint8_t port, uint16_t *buf)
{
    uint32_t out = 0U;

    while (out < LIGHT_RGB_TIM_RESET_LEAD_SLOTS)
    {
        buf[out++] = (uint16_t)LIGHT_RGB_TIM_CCR_RESET;
    }

    for (uint16_t i = 0U; i < LIGHT_RGB_LED_COUNT; i++)
    {
        uint8_t r = LightRGB_Scale(light_rgb_pixels[port][i][0]);
        uint8_t g = LightRGB_Scale(light_rgb_pixels[port][i][1]);
        uint8_t b = LightRGB_Scale(light_rgb_pixels[port][i][2]);
        uint8_t grb[3] = { g, r, b };

        for (uint8_t c = 0U; c < 3U; c++)
        {
            for (int8_t bit = 7; bit >= 0; bit--)
            {
                buf[out++] = ((grb[c] & (uint8_t)(1U << bit)) != 0U) ?
                             (uint16_t)LIGHT_RGB_TIM_CCR_1 : (uint16_t)LIGHT_RGB_TIM_CCR_0;
            }
        }
    }

    while (out < LIGHT_RGB_TIM_PWM_LEN)
    {
        buf[out++] = (uint16_t)LIGHT_RGB_TIM_CCR_RESET;
    }
}

static void LightRGB_BuildTimBuffer32(uint8_t port, uint32_t *buf)
{
    uint32_t out = 0U;

    while (out < LIGHT_RGB_TIM_RESET_LEAD_SLOTS)
    {
        buf[out++] = LIGHT_RGB_TIM_CCR_RESET;
    }

    for (uint16_t i = 0U; i < LIGHT_RGB_LED_COUNT; i++)
    {
        uint8_t r = LightRGB_Scale(light_rgb_pixels[port][i][0]);
        uint8_t g = LightRGB_Scale(light_rgb_pixels[port][i][1]);
        uint8_t b = LightRGB_Scale(light_rgb_pixels[port][i][2]);
        uint8_t grb[3] = { g, r, b };

        for (uint8_t c = 0U; c < 3U; c++)
        {
            for (int8_t bit = 7; bit >= 0; bit--)
            {
                buf[out++] = ((grb[c] & (uint8_t)(1U << bit)) != 0U) ?
                             LIGHT_RGB_TIM_CCR_1 : LIGHT_RGB_TIM_CCR_0;
            }
        }
    }

    while (out < LIGHT_RGB_TIM_PWM_LEN)
    {
        buf[out++] = LIGHT_RGB_TIM_CCR_RESET;
    }
}

static HAL_StatusTypeDef LightRGB_StartTimDma16(TIM_HandleTypeDef *htim,
                                                uint32_t mask,
                                                uint16_t *buf)
{
    HAL_StatusTypeDef st;

    __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_1, 0U);
    st = HAL_TIM_PWM_Start_DMA(htim, TIM_CHANNEL_1, (uint32_t *)buf, LIGHT_RGB_TIM_PWM_LEN);
    light_rgb_tim_last_hal_status = (uint32_t)st;

    if (st == HAL_OK)
    {
        light_rgb_tim_busy_mask |= mask;
        if (htim->Instance == TIM1) { light_rgb_tim1_show_count++; }
        else if (htim->Instance == TIM3) { light_rgb_tim3_show_count++; }
        else if (htim->Instance == TIM8) { light_rgb_tim8_show_count++; }
    }
    else
    {
        light_rgb_tim_error_count++;
    }

    return st;
}

static HAL_StatusTypeDef LightRGB_StartTimDma32(TIM_HandleTypeDef *htim,
                                                uint32_t mask,
                                                uint32_t *buf)
{
    HAL_StatusTypeDef st;

    __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_1, 0U);
    st = HAL_TIM_PWM_Start_DMA(htim, TIM_CHANNEL_1, buf, LIGHT_RGB_TIM_PWM_LEN);

    if (htim->Instance == TIM2)
    {
        light_rgb_tim2_last_hal_status = (uint32_t)st;
    }
    else if (htim->Instance == TIM5)
    {
        light_rgb_tim5_last_hal_status = (uint32_t)st;
    }
    light_rgb_tim_last_hal_status = (uint32_t)st;

    if (st == HAL_OK)
    {
        light_rgb_tim_busy_mask |= mask;
        if (htim->Instance == TIM2) { light_rgb_tim2_show_count++; }
        else if (htim->Instance == TIM5) { light_rgb_tim5_show_count++; }
    }
    else
    {
        light_rgb_tim_error_count++;
    }

    return st;
}

static void LightRGB_SetFixedOrderColors(void)
{
    /* Use physical order, not MCU port order.
     * Change light_rgb_physical_color_order[0..6] to tune the strip color sequence.
     */
    for (uint8_t lane = 0U; lane < 7U; lane++)
    {
        uint8_t r;
        uint8_t g;
        uint8_t b;
        uint8_t port = light_rgb_physical_to_port[lane];

        LightRGB_GetFixedLaneColor(lane, &r, &g, &b);
        LightRGB_SetPortAll(port, r, g, b);
    }
}

static uint8_t LightRGB_NoteToLane(uint8_t midi_note)
{
    switch ((uint8_t)(midi_note % 12U))
    {
        case 0U:  return 0U;  /* Do, High-Do */
        case 2U:  return 1U;  /* Re */
        case 4U:  return 2U;  /* Mi */
        case 5U:  return 3U;  /* Fa */
        case 7U:  return 4U;  /* Sol */
        case 9U:  return 5U;  /* La */
        case 11U: return 6U;  /* Si */
        default:  return (uint8_t)(midi_note % 7U);
    }
}

static uint8_t LightRGB_Mode0LaneEnabled(uint8_t lane)
{
    if (light_rgb_note_group == 2U)
    {
        /* Group 2: Sol/La/Si/High-Do = lanes 4/5/6/0. */
        if ((lane == 4U) || (lane == 5U) || (lane == 6U) || (lane == 0U))
        {
            return 1U;
        }
        return 0U;
    }

    /* Group 1: Do/Re/Mi/Fa = lanes 0/1/2/3. */
    if (lane <= 3U)
    {
        return 1U;
    }

    return 0U;
}


static uint8_t LightRGB_LaneHue(uint8_t lane)
{
    static const uint8_t hue[7U] =
    {
        0U,    /* Do: red */
        28U,   /* Re: orange/yellow */
        82U,   /* Mi: green */
        128U,  /* Fa: cyan */
        170U,  /* Sol: blue */
        205U,  /* La: purple */
        238U   /* Si: magenta/white edge */
    };

    if (lane >= 7U)
    {
        lane = 0U;
    }
    return hue[lane];
}

static uint8_t LightRGB_GameDirToPhysicalLane(uint8_t dir);

static uint8_t LightRGB_SatAdd8(uint8_t a, uint8_t b)
{
    uint16_t v = (uint16_t)a + (uint16_t)b;
    return (v > 255U) ? 255U : (uint8_t)v;
}

static uint8_t LightRGB_Max3(uint8_t r, uint8_t g, uint8_t b)
{
    uint8_t m = (r > g) ? r : g;
    return (m > b) ? m : b;
}

static void LightRGB_ForceHighlight(uint8_t *r, uint8_t *g, uint8_t *b, uint8_t min_peak)
{
    uint8_t maxv;
    uint16_t rr;
    uint16_t gg;
    uint16_t bb;

    if (min_peak < light_rgb_flow_highlight_min)
    {
        min_peak = light_rgb_flow_highlight_min;
    }

    maxv = LightRGB_Max3(*r, *g, *b);
    if (maxv == 0U)
    {
        *r = min_peak;
        *g = min_peak;
        *b = min_peak;
        return;
    }

    if (maxv >= min_peak)
    {
        return;
    }

    rr = ((uint16_t)(*r) * (uint16_t)min_peak + ((uint16_t)maxv / 2U)) / (uint16_t)maxv;
    gg = ((uint16_t)(*g) * (uint16_t)min_peak + ((uint16_t)maxv / 2U)) / (uint16_t)maxv;
    bb = ((uint16_t)(*b) * (uint16_t)min_peak + ((uint16_t)maxv / 2U)) / (uint16_t)maxv;

    *r = (rr > 255U) ? 255U : (uint8_t)rr;
    *g = (gg > 255U) ? 255U : (uint8_t)gg;
    *b = (bb > 255U) ? 255U : (uint8_t)bb;
}

static void LightRGB_AddWhiteCore(uint8_t *r, uint8_t *g, uint8_t *b, uint8_t amount)
{
    *r = LightRGB_SatAdd8(*r, amount);
    *g = LightRGB_SatAdd8(*g, amount);
    *b = LightRGB_SatAdd8(*b, amount);
}

static void LightRGB_MixFixedAndRainbow(uint8_t base_r,
                                        uint8_t base_g,
                                        uint8_t base_b,
                                        uint8_t hue,
                                        uint8_t base_scale,
                                        uint8_t rainbow_scale,
                                        uint8_t *r,
                                        uint8_t *g,
                                        uint8_t *b)
{
    uint8_t rr;
    uint8_t rg;
    uint8_t rb;

    LightRGB_Wheel(hue, &rr, &rg, &rb);

    *r = LightRGB_SatAdd8(LightRGB_Mul8(base_r, base_scale), LightRGB_Mul8(rr, rainbow_scale));
    *g = LightRGB_SatAdd8(LightRGB_Mul8(base_g, base_scale), LightRGB_Mul8(rg, rainbow_scale));
    *b = LightRGB_SatAdd8(LightRGB_Mul8(base_b, base_scale), LightRGB_Mul8(rb, rainbow_scale));
}


/* Shared low-brightness flowing background.
 * This is intentionally the same visual layer that MUSIC mode uses:
 * weak fixed strip tint + visible rainbow flow. Mode 0 and Mode 2 use this
 * as their background so all three modes have one consistent stage style.
 */
static void LightRGB_RenderSharedFlowBackgroundPixel(uint8_t lane, uint8_t index,
                                                     uint8_t *r, uint8_t *g, uint8_t *b)
{
    uint8_t base_r;
    uint8_t base_g;
    uint8_t base_b;

    *r = 0U;
    *g = 0U;
    *b = 0U;

    if ((light_rgb_mode1_background_enable == 0U) || (light_rgb_mode1_idle_dark != 0U))
    {
        return;
    }

    LightRGB_GetFixedLaneColor(lane, &base_r, &base_g, &base_b);

    {
        uint8_t bg = light_rgb_mode1_background_scale;

        if (light_rgb_mode1_background_breath_enable != 0U)
        {
            uint8_t wave = LightRGB_Tri8((uint8_t)(light_rgb_phase * 2U + index * 13U + lane * 29U));
            bg = (uint8_t)(bg + (wave >> 7U));
        }

        if (bg > 8U)
        {
            bg = 8U;
        }

        *r = LightRGB_Mul8(base_r, bg);
        *g = LightRGB_Mul8(base_g, bg);
        *b = LightRGB_Mul8(base_b, bg);
    }

    if (light_rgb_mode1_background_flow_enable != 0U)
    {
        uint8_t fr;
        uint8_t fg;
        uint8_t fb;
        uint8_t flow_wave = LightRGB_Tri8((uint8_t)(light_rgb_phase * 11U + lane * 53U + index * 31U));
        uint16_t flow_scale16 = (uint16_t)light_rgb_mode1_background_rainbow_scale +
                                (uint16_t)(flow_wave >> 2U);
        uint8_t flow_hue = (uint8_t)(light_rgb_phase * light_rgb_mode1_background_flow_speed +
                                     lane * 37U + index * 19U + light_rgb_music_index * 13U);

        if (flow_scale16 > 105U)
        {
            flow_scale16 = 105U;
        }

        LightRGB_Wheel(flow_hue, &fr, &fg, &fb);
        *r = LightRGB_SatAdd8(*r, LightRGB_Mul8(fr, (uint8_t)flow_scale16));
        *g = LightRGB_SatAdd8(*g, LightRGB_Mul8(fg, (uint8_t)flow_scale16));
        *b = LightRGB_SatAdd8(*b, LightRGB_Mul8(fb, (uint8_t)flow_scale16));
    }
}

static uint8_t LightRGB_VolumeLiquidScale(uint8_t velocity, uint8_t phase_offset)
{
    uint8_t wave = LightRGB_Tri8((uint8_t)(light_rgb_phase * 9U + phase_offset));
    uint16_t base = (uint16_t)84U + ((uint16_t)velocity * 132U) / 127U;
    uint16_t liquid = ((uint16_t)wave * (uint16_t)light_rgb_liquid_wave_strength) / 255U;

    base += liquid;
    if (base > 255U)
    {
        base = 255U;
    }
    return (uint8_t)base;
}

static uint8_t LightRGB_Mode0GetDisplayFill(void)
{
    uint8_t fill;

    if (light_rgb_mode0_anim_enable == 0U)
    {
        fill = light_rgb_active_fill_count;
    }
    else
    {
        fill = light_rgb_mode0_anim_fill_current;
    }

    if (fill > LIGHT_RGB_LED_COUNT)
    {
        fill = LIGHT_RGB_LED_COUNT;
    }
    return fill;
}


static uint8_t LightRGB_Rand8(void)
{
    uint8_t x = light_rgb_mode0_rng_seed;

    if (x == 0U)
    {
        x = 0xA7U;
    }

    /* Small xorshift generator; deterministic, cheap, good enough for LED variation. */
    x ^= (uint8_t)(x << 3U);
    x ^= (uint8_t)(x >> 5U);
    x ^= (uint8_t)(x << 1U);

    if (x == 0U)
    {
        x = 0x5DU;
    }

    light_rgb_mode0_rng_seed = x;
    return x;
}

static void LightRGB_Mode0UpdateSpeedLevel(uint32_t now)
{
    /* No gesture/timing dependency. This function is kept only so older Watch
     * variables remain meaningful. The level is a random visual speed tag.
     */
    uint8_t rnd;

    light_rgb_mode0_note_interval_ms = 0U;
    light_rgb_mode0_last_note_tick = now;

    rnd = LightRGB_Rand8();
    light_rgb_mode0_speed_level = (uint8_t)(1U + (rnd % 5U));
}

static uint8_t LightRGB_Mode0ComputeFill(uint8_t velocity)
{
    uint8_t min_fill = light_rgb_mode0_fill_min;
    uint8_t max_fill = light_rgb_mode0_fill_max;
    uint8_t range;
    uint8_t rnd;
    int16_t fill;

    (void)velocity;  /* Mode 0 visual length is now show-random, not performance-speed based. */

    if (min_fill < 1U)
    {
        min_fill = 1U;
    }
    if (max_fill > LIGHT_RGB_LED_COUNT)
    {
        max_fill = LIGHT_RGB_LED_COUNT;
    }
    if (max_fill < min_fill)
    {
        max_fill = min_fill;
    }

    if (light_rgb_mode0_random_fill_enable == 0U)
    {
        fill = (int16_t)((uint16_t)min_fill + (uint16_t)max_fill) / 2;
    }
    else
    {
        range = (uint8_t)(max_fill - min_fill);
        rnd = LightRGB_Rand8();

        /* Main random length. This is the key change: it is independent of
         * note interval, so unstable MGC timing will not affect the visual.
         */
        fill = (int16_t)min_fill + (int16_t)(rnd % (uint8_t)(range + 1U));

        /* Optional extra variation. Default is 0 so every trigger stays strictly in
         * the requested 9..14 LED range without post-jitter distortion.
         */
        if (light_rgb_mode0_fill_jitter > 0U)
        {
            uint8_t jitter = light_rgb_mode0_fill_jitter;
            int16_t signed_jitter;

            if (jitter > 2U)
            {
                jitter = 2U;
            }

            signed_jitter = (int16_t)(LightRGB_Rand8() % (uint8_t)((jitter * 2U) + 1U)) - (int16_t)jitter;
            fill += signed_jitter;
        }

        /* Avoid repeatedly looking identical. */
        if ((uint8_t)fill == light_rgb_mode0_last_fill)
        {
            if (fill < (int16_t)max_fill)
            {
                fill++;
            }
            else if (fill > (int16_t)min_fill)
            {
                fill--;
            }
        }

        /* Full length is now allowed. The requested random range is 9..14 LEDs,
         * so 14 LEDs must remain possible and visible during demonstration.
         */
    }

    if (fill < (int16_t)min_fill)
    {
        fill = (int16_t)min_fill;
    }
    if (fill > (int16_t)max_fill)
    {
        fill = (int16_t)max_fill;
    }

    light_rgb_mode0_last_fill = (uint8_t)fill;
    return (uint8_t)fill;
}

static uint8_t LightRGB_ComputeAnimStartFill(uint8_t target_fill)
{
    uint8_t min_start = light_rgb_anim_start_fill_min;
    uint8_t max_start = light_rgb_anim_start_fill_max;
    uint8_t range;
    uint8_t start;

    if (min_start > LIGHT_RGB_LED_COUNT)
    {
        min_start = LIGHT_RGB_LED_COUNT;
    }
    if (max_start > LIGHT_RGB_LED_COUNT)
    {
        max_start = LIGHT_RGB_LED_COUNT;
    }
    if (max_start < min_start)
    {
        max_start = min_start;
    }

    if (target_fill > LIGHT_RGB_LED_COUNT)
    {
        target_fill = LIGHT_RGB_LED_COUNT;
    }

    /* Starting fill must not be higher than the final target, otherwise the
     * visible rise stage would disappear. The requested 0..7 range is below
     * the default 9..14 target, but this clamp keeps Watch edits safe.
     */
    if (max_start > target_fill)
    {
        max_start = target_fill;
    }
    if (min_start > max_start)
    {
        min_start = max_start;
    }

    if (light_rgb_anim_start_random_enable == 0U)
    {
        start = min_start;
    }
    else
    {
        range = (uint8_t)(max_start - min_start);
        start = (uint8_t)(min_start + (LightRGB_Rand8() % (uint8_t)(range + 1U)));
    }

    light_rgb_anim_last_start_fill = start;
    return start;
}

static void LightRGB_Mode0AnimTick(void)
{
    uint8_t step;

    if (light_rgb_mode0_anim_enable == 0U)
    {
        light_rgb_mode0_anim_fill_current = light_rgb_active_fill_count;
        light_rgb_mode0_anim_fill_target = light_rgb_active_fill_count;
        light_rgb_mode0_anim_phase = 0U;
        light_rgb_mode0_anim_hold_count = 0U;
        return;
    }

    if (light_rgb_mode0_anim_fill_target > LIGHT_RGB_LED_COUNT)
    {
        light_rgb_mode0_anim_fill_target = LIGHT_RGB_LED_COUNT;
    }
    if (light_rgb_mode0_anim_fill_current > LIGHT_RGB_LED_COUNT)
    {
        light_rgb_mode0_anim_fill_current = LIGHT_RGB_LED_COUNT;
    }

    switch (light_rgb_mode0_anim_phase)
    {
        case 1U:  /* rise */
            step = light_rgb_mode0_anim_rise_step;
            if (step == 0U) { step = 1U; }

            if (light_rgb_mode0_anim_fill_current < light_rgb_mode0_anim_fill_target)
            {
                uint16_t next = (uint16_t)light_rgb_mode0_anim_fill_current + (uint16_t)step;
                if (next > light_rgb_mode0_anim_fill_target)
                {
                    next = light_rgb_mode0_anim_fill_target;
                }
                light_rgb_mode0_anim_fill_current = (uint8_t)next;
            }
            else
            {
                light_rgb_mode0_anim_phase = 2U;
                light_rgb_mode0_anim_hold_count = light_rgb_mode0_anim_hold_frames;
            }
            break;

        case 2U:  /* hold */
            if (light_rgb_mode0_anim_hold_count > 0U)
            {
                light_rgb_mode0_anim_hold_count--;
            }
            else
            {
                light_rgb_mode0_anim_phase = 3U;
            }
            break;

        case 3U:  /* fall */
            step = light_rgb_mode0_anim_fall_step;
            if (step == 0U) { step = 1U; }

            if (light_rgb_mode0_anim_fill_current > step)
            {
                light_rgb_mode0_anim_fill_current = (uint8_t)(light_rgb_mode0_anim_fill_current - step);
            }
            else
            {
                light_rgb_mode0_anim_fill_current = 0U;
                light_rgb_mode0_anim_phase = 0U;
                light_rgb_mode0_anim_fill_target = 0U;
            }
            break;

        default:
            light_rgb_mode0_anim_phase = 0U;
            break;
    }
}

static uint8_t LightRGB_Mode1GetDisplayFill(void)
{
    uint8_t fill;

    if (light_rgb_mode1_anim_enable == 0U)
    {
        fill = light_rgb_mode1_anim_fill_target;
    }
    else
    {
        fill = light_rgb_mode1_anim_fill_current;
    }

    if (fill > LIGHT_RGB_LED_COUNT)
    {
        fill = LIGHT_RGB_LED_COUNT;
    }
    return fill;
}

static void LightRGB_Mode1AnimTick(void)
{
    uint8_t step;

    if (light_rgb_mode1_anim_enable == 0U)
    {
        light_rgb_mode1_anim_fill_current = light_rgb_mode1_anim_fill_target;
        light_rgb_mode1_anim_phase = 0U;
        light_rgb_mode1_anim_hold_count = 0U;
        return;
    }

    if (light_rgb_mode1_anim_fill_target > LIGHT_RGB_LED_COUNT)
    {
        light_rgb_mode1_anim_fill_target = LIGHT_RGB_LED_COUNT;
    }
    if (light_rgb_mode1_anim_fill_current > LIGHT_RGB_LED_COUNT)
    {
        light_rgb_mode1_anim_fill_current = LIGHT_RGB_LED_COUNT;
    }

    switch (light_rgb_mode1_anim_phase)
    {
        case 1U:  /* rise */
            step = light_rgb_mode1_anim_rise_step;
            if (step == 0U) { step = 1U; }

            if (light_rgb_mode1_anim_fill_current < light_rgb_mode1_anim_fill_target)
            {
                uint16_t next = (uint16_t)light_rgb_mode1_anim_fill_current + (uint16_t)step;
                if (next > light_rgb_mode1_anim_fill_target)
                {
                    next = light_rgb_mode1_anim_fill_target;
                }
                light_rgb_mode1_anim_fill_current = (uint8_t)next;
            }
            else
            {
                light_rgb_mode1_anim_phase = 2U;
                light_rgb_mode1_anim_hold_count = light_rgb_mode1_anim_hold_frames;
            }
            break;

        case 2U:  /* hold */
            if (light_rgb_mode1_anim_hold_count > 0U)
            {
                light_rgb_mode1_anim_hold_count--;
            }
            else
            {
                light_rgb_mode1_anim_phase = 3U;
            }
            break;

        case 3U:  /* fall */
            step = light_rgb_mode1_anim_fall_step;
            if (step == 0U) { step = 1U; }

            if (light_rgb_mode1_anim_fill_current > step)
            {
                light_rgb_mode1_anim_fill_current = (uint8_t)(light_rgb_mode1_anim_fill_current - step);
            }
            else
            {
                light_rgb_mode1_anim_fill_current = 0U;
                light_rgb_mode1_anim_fill_target = 0U;
                light_rgb_mode1_anim_phase = 0U;
            }
            break;

        default:
            light_rgb_mode1_anim_phase = 0U;
            break;
    }
}

static void LightRGB_RenderMode0FixedColors(void)
{
    uint8_t fill = LightRGB_Mode0GetDisplayFill();
    uint8_t active_velocity = light_rgb_active_velocity;

    if ((light_rgb_mode0_anim_enable == 0U) && (fill < 1U))
    {
        fill = 1U;
    }
    if (fill > LIGHT_RGB_LED_COUNT)
    {
        fill = LIGHT_RGB_LED_COUNT;
    }
    if (active_velocity < 20U)
    {
        active_velocity = 20U;
    }

    LightRGB_Clear();

    for (uint8_t lane = 0U; lane < 7U; lane++)
    {
        uint8_t port = light_rgb_physical_to_port[lane];
        uint8_t base_r;
        uint8_t base_g;
        uint8_t base_b;

        LightRGB_GetFixedLaneColor(lane, &base_r, &base_g, &base_b);

        for (uint8_t i = 0U; i < LIGHT_RGB_LED_COUNT; i++)
        {
            uint8_t r;
            uint8_t g;
            uint8_t b;
            uint8_t hue = (uint8_t)(light_rgb_phase * 5U + lane * 29U + i * 13U);

            /* Same flowing rainbow background as Mode 1. */
            LightRGB_RenderSharedFlowBackgroundPixel(lane, i, &r, &g, &b);

            if ((LightRGB_Mode0LaneEnabled(lane) != 0U) && (lane == light_rgb_active_lane) && (i < fill))
            {
                uint8_t liquid = LightRGB_VolumeLiquidScale(active_velocity, (uint8_t)(i * 23U + lane * 17U));

                LightRGB_MixFixedAndRainbow(base_r, base_g, base_b, hue, liquid, 175U, &r, &g, &b);
                LightRGB_ForceHighlight(&r, &g, &b, 248U);

                if (i == (fill - 1U))
                {
                    LightRGB_AddWhiteCore(&r, &g, &b, light_rgb_flow_white_core);
                    LightRGB_ForceHighlight(&r, &g, &b, 255U);
                }
            }

            LightRGB_SetPortPixel(port, i, r, g, b);
        }
    }
}



static void LightRGB_RenderMode1FixedColors(void)
{
    uint8_t active_lane = LightRGB_NoteToLane(light_rgb_music_note);
    uint8_t velocity = light_rgb_mode1_pulse;
    uint8_t fill = LightRGB_Mode1GetDisplayFill();

    if ((fill == 0U) && (light_rgb_mode1_anim_phase == 0U) &&
        (light_rgb_mode1_idle_dark != 0U) && (light_rgb_mode1_background_enable == 0U))
    {
        LightRGB_Clear();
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
    if (fill > LIGHT_RGB_LED_COUNT)
    {
        fill = LIGHT_RGB_LED_COUNT;
    }

    LightRGB_Clear();

    for (uint8_t lane = 0U; lane < 7U; lane++)
    {
        uint8_t port = light_rgb_physical_to_port[lane];
        uint8_t base_r;
        uint8_t base_g;
        uint8_t base_b;

        LightRGB_GetFixedLaneColor(lane, &base_r, &base_g, &base_b);

        for (uint8_t i = 0U; i < LIGHT_RGB_LED_COUNT; i++)
        {
            uint8_t r = 0U;
            uint8_t g = 0U;
            uint8_t b = 0U;
            uint8_t hue = (uint8_t)(light_rgb_phase * 6U + lane * 23U + i * 16U + light_rgb_music_note);

            /* Mode 1 idle/background layer.
             * Keep the seven strip colors visible, but add a low-brightness
             * rainbow flow so MUSIC mode does not look static. This is still
             * only background: it does not pre-light the target note, and the
             * active strip animation below still runs only after a correct gesture.
             */
            if ((light_rgb_mode1_background_enable != 0U) && (light_rgb_mode1_idle_dark == 0U))
            {
                uint8_t bg = light_rgb_mode1_background_scale;

                if (light_rgb_mode1_background_breath_enable != 0U)
                {
                    uint8_t wave = LightRGB_Tri8((uint8_t)(light_rgb_phase * 2U + i * 13U + lane * 29U));
                    bg = (uint8_t)(bg + (wave >> 7U));
                }

                /* Keep only a weak tint of the seven physical strip colors.
                 * The visible background is now a moving rainbow layer.
                 * Previous versions mixed only a tiny rainbow component into the
                 * fixed strip color, so MUSIC mode still looked static.
                 */
                if (bg > 8U)
                {
                    bg = 8U;
                }

                r = LightRGB_Mul8(base_r, bg);
                g = LightRGB_Mul8(base_g, bg);
                b = LightRGB_Mul8(base_b, bg);

                if (light_rgb_mode1_background_flow_enable != 0U)
                {
                    uint8_t fr;
                    uint8_t fg;
                    uint8_t fb;
                    uint8_t flow_wave = LightRGB_Tri8((uint8_t)(light_rgb_phase * 11U + lane * 53U + i * 31U));
                    uint16_t flow_scale16 = (uint16_t)light_rgb_mode1_background_rainbow_scale +
                                            (uint16_t)(flow_wave >> 2U);
                    uint8_t flow_scale;
                    uint8_t flow_hue = (uint8_t)(light_rgb_phase * light_rgb_mode1_background_flow_speed +
                                                 lane * 37U + i * 19U + light_rgb_music_index * 13U);

                    if (flow_scale16 > 105U)
                    {
                        flow_scale16 = 105U;
                    }
                    flow_scale = (uint8_t)flow_scale16;

                    LightRGB_Wheel(flow_hue, &fr, &fg, &fb);
                    r = LightRGB_SatAdd8(r, LightRGB_Mul8(fr, flow_scale));
                    g = LightRGB_SatAdd8(g, LightRGB_Mul8(fg, flow_scale));
                    b = LightRGB_SatAdd8(b, LightRGB_Mul8(fb, flow_scale));
                }
            }

            if ((lane == active_lane) && (i < fill))
            {
                uint8_t liquid = LightRGB_VolumeLiquidScale(velocity, (uint8_t)(i * 21U + lane * 33U));
                LightRGB_MixFixedAndRainbow(base_r, base_g, base_b, hue, liquid, 150U, &r, &g, &b);
                LightRGB_ForceHighlight(&r, &g, &b, 248U);

                if (i == (fill - 1U))
                {
                    LightRGB_AddWhiteCore(&r, &g, &b, light_rgb_flow_white_core);
                    LightRGB_ForceHighlight(&r, &g, &b, 255U);
                }
            }
            else if ((lane == active_lane) && (fill > 0U) &&
                     (i < (uint8_t)(fill + 2U)) && (i < LIGHT_RGB_LED_COUNT))
            {
                /* A very short dim tail only while the active strip is moving. */
                uint8_t tail = 5U;
                LightRGB_MixFixedAndRainbow(base_r, base_g, base_b, hue, tail, 4U, &r, &g, &b);
            }

            LightRGB_SetPortPixel(port, i, r, g, b);
        }
    }
}

static void LightRGB_RenderMode2FixedColors(void)
{
    uint8_t target_lane = LightRGB_GameDirToPhysicalLane(light_rgb_game_target_dir);
    uint8_t target_r;
    uint8_t target_g;
    uint8_t target_b;

    LightRGB_Clear();
    LightRGB_GetFixedLaneColor(target_lane, &target_r, &target_g, &target_b);

    for (uint8_t lane = 0U; lane < 7U; lane++)
    {
        uint8_t port = light_rgb_physical_to_port[lane];
        uint8_t base_r;
        uint8_t base_g;
        uint8_t base_b;

        LightRGB_GetFixedLaneColor(lane, &base_r, &base_g, &base_b);

        for (uint8_t i = 0U; i < LIGHT_RGB_LED_COUNT; i++)
        {
            uint8_t r;
            uint8_t g;
            uint8_t b;
            uint8_t hue = (uint8_t)(170U + light_rgb_phase * 5U + lane * 19U + i * 11U);
            uint8_t wave = LightRGB_Tri8((uint8_t)(light_rgb_phase * 6U + lane * 37U + i * 18U));

            /* Same flowing rainbow background as Mode 1. */
            LightRGB_RenderSharedFlowBackgroundPixel(lane, i, &r, &g, &b);

            if (light_rgb_game_state == LIGHT_RGB_GAME_STATE_READY)
            {
                if (lane == target_lane)
                {
                    uint8_t ready_scale = (uint8_t)(90U + (wave >> 2U));
                    LightRGB_MixFixedAndRainbow(target_r, target_g, target_b,
                                                (uint8_t)(hue + 70U), ready_scale, 85U, &r, &g, &b);
                    LightRGB_AddWhiteCore(&r, &g, &b, 80U);
                    LightRGB_ForceHighlight(&r, &g, &b, 255U);
                }
            }
            else if (light_rgb_game_state == LIGHT_RGB_GAME_STATE_RESULT)
            {
                if ((light_rgb_game_result == LIGHT_RGB_GAME_RESULT_MISS) ||
                    (light_rgb_game_result == LIGHT_RGB_GAME_RESULT_WRONG))
                {
                    uint8_t flash = (uint8_t)(120U + (LightRGB_Tri8((uint8_t)(light_rgb_phase * 32U)) >> 1U));
                    r = flash;
                    g = 0U;
                    b = 0U;
                }
                else
                {
                    uint8_t sparkle = (uint8_t)(160U + (wave >> 1U));
                    LightRGB_Wheel((uint8_t)(light_rgb_phase * 9U + lane * 32U + i * 13U), &r, &g, &b);
                    r = LightRGB_Mul8(r, sparkle);
                    g = LightRGB_Mul8(g, sparkle);
                    b = LightRGB_Mul8(b, sparkle);

                    if (lane == target_lane)
                    {
                        r = LightRGB_SatAdd8(r, 70U);
                        g = LightRGB_SatAdd8(g, 70U);
                        b = LightRGB_SatAdd8(b, 70U);
                    }
                }
            }
            else if (lane == target_lane)
            {
                uint8_t progress = light_rgb_game_progress;
                uint8_t dist;
                uint8_t core;

                if (progress >= LIGHT_RGB_LED_COUNT)
                {
                    progress = (uint8_t)(LIGHT_RGB_LED_COUNT - 1U);
                }

                if (progress >= i)
                {
                    dist = (uint8_t)(progress - i);
                }
                else
                {
                    dist = (uint8_t)(i - progress);
                }

                if (dist == 0U)
                {
                    core = 255U;
                }
                else if (dist == 1U)
                {
                    core = 205U;
                }
                else if (dist == 2U)
                {
                    core = 145U;
                }
                else if (dist == 3U)
                {
                    core = 85U;
                }
                else
                {
                    core = (uint8_t)(3U + (wave >> 7U));
                }

                LightRGB_MixFixedAndRainbow(target_r, target_g, target_b,
                                            (uint8_t)(hue + 96U), core, 105U, &r, &g, &b);

                if (dist == 0U)
                {
                    LightRGB_AddWhiteCore(&r, &g, &b, light_rgb_game_target_contrast);
                    LightRGB_ForceHighlight(&r, &g, &b, 255U);
                }
                else if (dist == 1U)
                {
                    LightRGB_ForceHighlight(&r, &g, &b, 252U);
                }
                else if (dist == 2U)
                {
                    LightRGB_ForceHighlight(&r, &g, &b, 236U);
                }
                else if (dist == 3U)
                {
                    LightRGB_ForceHighlight(&r, &g, &b, 215U);
                }
            }
            else if (light_rgb_game_state == LIGHT_RGB_GAME_STATE_JUDGE)
            {
                r = LightRGB_SatAdd8(r, LightRGB_Mul8(base_r, 3U));
                g = LightRGB_SatAdd8(g, LightRGB_Mul8(base_g, 3U));
                b = LightRGB_SatAdd8(b, LightRGB_Mul8(base_b, 3U));
            }

            LightRGB_SetPortPixel(port, i, r, g, b);
        }
    }
}



static void LightRGB_RenderMode0(void)
{
    if (light_rgb_fixed_strip_color_mode != 0U)
    {
        LightRGB_RenderMode0FixedColors();
        return;
    }

    uint8_t fill = LightRGB_Mode0GetDisplayFill();
    uint8_t active_velocity = light_rgb_active_velocity;

    if ((light_rgb_mode0_anim_enable == 0U) && (fill < 1U))
    {
        fill = 1U;
    }
    if (fill > LIGHT_RGB_LED_COUNT)
    {
        fill = LIGHT_RGB_LED_COUNT;
    }
    if (active_velocity < 20U)
    {
        active_velocity = 20U;
    }

    LightRGB_Clear();

    for (uint8_t lane = 0U; lane < 7U; lane++)
    {
        uint8_t port = light_rgb_physical_to_port[lane];
        uint8_t base_hue = LightRGB_LaneHue(lane);

        for (uint8_t i = 0U; i < LIGHT_RGB_LED_COUNT; i++)
        {
            uint8_t r;
            uint8_t g;
            uint8_t b;

            LightRGB_RenderSharedFlowBackgroundPixel(lane, i, &r, &g, &b);

            if ((LightRGB_Mode0LaneEnabled(lane) != 0U) && (lane == light_rgb_active_lane) && (i < fill))
            {
                uint8_t wave = LightRGB_Tri8((uint8_t)(light_rgb_phase * 8U + i * 22U));
                uint8_t hue = (uint8_t)(base_hue + light_rgb_phase * 5U + i * 13U);
                uint16_t tmp_intensity = (uint16_t)(135U + (wave >> 1U));

                if (light_rgb_mode0_energy > 90U)
                {
                    tmp_intensity += 25U;
                }
                if (tmp_intensity > 255U)
                {
                    tmp_intensity = 255U;
                }
                if (tmp_intensity < 90U)
                {
                    tmp_intensity = 90U;
                }

                LightRGB_Wheel(hue, &r, &g, &b);
                r = LightRGB_Mul8(r, (uint8_t)tmp_intensity);
                g = LightRGB_Mul8(g, (uint8_t)tmp_intensity);
                b = LightRGB_Mul8(b, (uint8_t)tmp_intensity);

                if (i == (fill - 1U))
                {
                    LightRGB_AddWhiteCore(&r, &g, &b, light_rgb_flow_white_core);
                    LightRGB_ForceHighlight(&r, &g, &b, 255U);
                }
            }

            LightRGB_SetPortPixel(port, i, r, g, b);
        }
    }
}


static void LightRGB_RenderMode1(void)
{
    if (light_rgb_fixed_strip_color_mode != 0U)
    {
        LightRGB_RenderMode1FixedColors();
        return;
    }

    uint8_t active_lane = LightRGB_NoteToLane(light_rgb_music_note);
    uint8_t fill = LightRGB_Mode1GetDisplayFill();
    uint8_t velocity = light_rgb_mode1_pulse;
    uint8_t r;
    uint8_t g;
    uint8_t b;

    if ((fill == 0U) && (light_rgb_mode1_anim_phase == 0U) &&
        (light_rgb_mode1_idle_dark != 0U) && (light_rgb_mode1_background_enable == 0U))
    {
        LightRGB_Clear();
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
    if (fill > LIGHT_RGB_LED_COUNT)
    {
        fill = LIGHT_RGB_LED_COUNT;
    }

    LightRGB_Clear();

    for (uint8_t lane = 0U; lane < 7U; lane++)
    {
        uint8_t port = light_rgb_physical_to_port[lane];
        uint8_t base_hue = LightRGB_LaneHue(lane);

        for (uint8_t i = 0U; i < LIGHT_RGB_LED_COUNT; i++)
        {
            if ((light_rgb_mode1_background_enable != 0U) && (light_rgb_mode1_idle_dark == 0U))
            {
                uint8_t bg = light_rgb_mode1_background_scale;
                uint8_t bg_hue;
                uint8_t flow_wave;
                uint8_t flow_scale;

                if (light_rgb_mode1_background_flow_enable != 0U)
                {
                    bg_hue = (uint8_t)(base_hue + light_rgb_phase * light_rgb_mode1_background_flow_speed +
                                       lane * 29U + i * 15U + light_rgb_music_index * 11U);
                    flow_wave = LightRGB_Tri8((uint8_t)(light_rgb_phase * 6U + i * 23U + lane * 41U));
                    flow_scale = (uint8_t)(light_rgb_mode1_background_rainbow_scale + (flow_wave >> 6U));
                }
                else
                {
                    bg_hue = (uint8_t)(base_hue + i * 3U);
                    flow_scale = 0U;
                }

                if (light_rgb_mode1_background_breath_enable != 0U)
                {
                    uint8_t wave = LightRGB_Tri8((uint8_t)(light_rgb_phase * 2U + i * 13U + lane * 29U));
                    bg = (uint8_t)(bg + (wave >> 7U));
                }

                LightRGB_Wheel(bg_hue, &r, &g, &b);

                if (light_rgb_mode1_background_flow_enable != 0U)
                {
                    bg = (uint8_t)(bg + flow_scale);
                    if (bg > 105U)
                    {
                        bg = 105U;
                    }
                }

                LightRGB_SetPortPixel(port, i, LightRGB_Mul8(r, bg), LightRGB_Mul8(g, bg), LightRGB_Mul8(b, bg));
            }

            if ((lane == active_lane) && (i < fill))
            {
                uint8_t hue = (uint8_t)(base_hue + light_rgb_phase * 5U + i * 13U + light_rgb_music_index * 7U);
                uint8_t scale = LightRGB_VolumeLiquidScale(velocity, (uint8_t)(i * 19U + lane * 29U));

                LightRGB_Wheel(hue, &r, &g, &b);
                r = LightRGB_Mul8(r, scale);
                g = LightRGB_Mul8(g, scale);
                b = LightRGB_Mul8(b, scale);
                LightRGB_ForceHighlight(&r, &g, &b, 248U);

                if (i == (fill - 1U))
                {
                    LightRGB_AddWhiteCore(&r, &g, &b, light_rgb_flow_white_core);
                    LightRGB_ForceHighlight(&r, &g, &b, 255U);
                }

                LightRGB_SetPortPixel(port, i, r, g, b);
            }
            else if ((lane == active_lane) && (fill > 0U) &&
                     (i < (uint8_t)(fill + 2U)) && (i < LIGHT_RGB_LED_COUNT))
            {
                LightRGB_Wheel((uint8_t)(base_hue + light_rgb_phase * 2U + i * 5U), &r, &g, &b);
                LightRGB_SetPortPixel(port, i,
                                      LightRGB_Mul8(r, 5U),
                                      LightRGB_Mul8(g, 5U),
                                      LightRGB_Mul8(b, 5U));
            }
        }
    }
}

static uint8_t LightRGB_GameDirToPhysicalLane(uint8_t dir)
{
    /* Mode 2 shows Do/Re/Mi/Fa instead of pure direction lanes.
       Mapping is the same as mode 0 group 1:
         Do = RIGHT -> physical 1
         Re = LEFT  -> physical 2
         Mi = UP    -> physical 3
         Fa = DOWN  -> physical 4 */
    switch (dir)
    {
        case 2U: return 0U;  /* RIGHT -> Do -> physical 1 */
        case 4U: return 1U;  /* LEFT  -> Re -> physical 2 */
        case 1U: return 2U;  /* UP    -> Mi -> physical 3 */
        case 3U: return 3U;  /* DOWN  -> Fa -> physical 4 */
        default: return 3U;
    }
}

static void LightRGB_GameDirColor(uint8_t dir, uint8_t *r, uint8_t *g, uint8_t *b)
{
    switch (dir)
    {
        case 2U:  /* Do: red */
            *r = 255U; *g = 0U;   *b = 0U;   break;
        case 4U:  /* Re: yellow/orange */
            *r = 255U; *g = 180U; *b = 0U;   break;
        case 1U:  /* Mi: green */
            *r = 0U;   *g = 255U; *b = 60U;  break;
        case 3U:  /* Fa: cyan/blue */
            *r = 0U;   *g = 180U; *b = 255U; break;
        default:
            *r = 255U; *g = 255U; *b = 255U; break;
    }
}

static void LightRGB_RenderMode2(void)
{
    if (light_rgb_fixed_strip_color_mode != 0U)
    {
        LightRGB_RenderMode2FixedColors();
        return;
    }

    uint8_t r;
    uint8_t g;
    uint8_t b;
    uint8_t target_lane;
    uint8_t center_port;

    LightRGB_Clear();

    target_lane = LightRGB_GameDirToPhysicalLane(light_rgb_game_target_dir);
    center_port = light_rgb_physical_to_port[4U];

    /* Background stage: edge lanes are soft rainbow, center is a judge zone. */
    for (uint8_t lane = 0U; lane < 7U; lane++)
    {
        uint8_t port = light_rgb_physical_to_port[lane];

        for (uint8_t i = 0U; i < LIGHT_RGB_LED_COUNT; i++)
        {
            uint8_t hue = (uint8_t)(lane * 31U + i * 9U + light_rgb_phase * 3U);
            uint8_t wave = LightRGB_Tri8((uint8_t)(light_rgb_phase * 4U + lane * 37U + i * 19U));
            uint8_t intensity = 4U;

            if ((lane == 0U) || (lane == 6U))
            {
                intensity = (uint8_t)(10U + (wave >> 4U));
            }
            else if (lane == 4U)
            {
                intensity = (uint8_t)(18U + (wave >> 4U));
                hue = (uint8_t)(160U + light_rgb_phase * 4U + i * 6U);
            }
            else
            {
                intensity = (uint8_t)(4U + (wave >> 6U));
            }

            LightRGB_Wheel(hue, &r, &g, &b);
            LightRGB_SetPortPixel(port, i,
                                  LightRGB_Mul8(r, intensity),
                                  LightRGB_Mul8(g, intensity),
                                  LightRGB_Mul8(b, intensity));
        }
    }

    if (light_rgb_game_state == LIGHT_RGB_GAME_STATE_READY)
    {
        /* Center breath while waiting / ready. */
        for (uint8_t i = 0U; i < LIGHT_RGB_LED_COUNT; i++)
        {
            uint8_t wave = LightRGB_Tri8((uint8_t)(light_rgb_phase * 6U + i * 22U));
            uint8_t intensity = (uint8_t)(35U + (wave >> 2U));
            LightRGB_SetPortPixel(center_port, i, intensity, intensity, intensity);
        }
        return;
    }

    if (light_rgb_game_state == LIGHT_RGB_GAME_STATE_RESULT)
    {
        if ((light_rgb_game_result == LIGHT_RGB_GAME_RESULT_MISS) ||
            (light_rgb_game_result == LIGHT_RGB_GAME_RESULT_WRONG))
        {
            /* Miss / wrong: red warning flash. */
            uint8_t flash = (uint8_t)(160U + (LightRGB_Tri8((uint8_t)(light_rgb_phase * 32U)) >> 2U));
            for (uint8_t lane = 0U; lane < 7U; lane++)
            {
                uint8_t port = light_rgb_physical_to_port[lane];
                for (uint8_t i = 0U; i < LIGHT_RGB_LED_COUNT; i++)
                {
                    LightRGB_SetPortPixel(port, i, flash, 0U, 0U);
                }
            }
        }
        else
        {
            /* Hit: rainbow burst across all strips. */
            for (uint8_t lane = 0U; lane < 7U; lane++)
            {
                uint8_t port = light_rgb_physical_to_port[lane];
                for (uint8_t i = 0U; i < LIGHT_RGB_LED_COUNT; i++)
                {
                    uint8_t hue = (uint8_t)(light_rgb_phase * 12U + lane * 24U + i * 18U);
                    uint8_t intensity = (light_rgb_game_result == LIGHT_RGB_GAME_RESULT_PERFECT) ? 240U : 175U;
                    LightRGB_Wheel(hue, &r, &g, &b);
                    LightRGB_SetPortPixel(port, i,
                                          LightRGB_Mul8(r, intensity),
                                          LightRGB_Mul8(g, intensity),
                                          LightRGB_Mul8(b, intensity));
                }
            }
        }
        return;
    }

    /* Flying / judge: target lane shows a comet moving to the judge zone. */
    if ((light_rgb_game_state == LIGHT_RGB_GAME_STATE_FLYING) ||
        (light_rgb_game_state == LIGHT_RGB_GAME_STATE_JUDGE))
    {
        uint8_t target_port = light_rgb_physical_to_port[target_lane];
        uint8_t progress = light_rgb_game_progress;
        uint8_t base_r;
        uint8_t base_g;
        uint8_t base_b;

        if (progress >= LIGHT_RGB_LED_COUNT)
        {
            progress = (uint8_t)(LIGHT_RGB_LED_COUNT - 1U);
        }

        LightRGB_GameDirColor(light_rgb_game_target_dir, &base_r, &base_g, &base_b);

        for (uint8_t i = 0U; i < LIGHT_RGB_LED_COUNT; i++)
        {
            uint8_t dist;
            uint8_t intensity;
            uint8_t liquid;

            if (progress >= i)
            {
                dist = (uint8_t)(progress - i);
            }
            else
            {
                dist = (uint8_t)(i - progress);
            }

            liquid = LightRGB_Tri8((uint8_t)(light_rgb_phase * 11U + i * 23U));

            if (dist == 0U)
            {
                intensity = 255U;
            }
            else if (dist == 1U)
            {
                intensity = 190U;
            }
            else if (dist == 2U)
            {
                intensity = 120U;
            }
            else if (dist == 3U)
            {
                intensity = 70U;
            }
            else
            {
                intensity = (uint8_t)(14U + (liquid >> 5U));
            }

            LightRGB_SetPortPixel(target_port, i,
                                  LightRGB_Mul8(base_r, intensity),
                                  LightRGB_Mul8(base_g, intensity),
                                  LightRGB_Mul8(base_b, intensity));
        }

        /* Judge window: center white strobe. */
        if (light_rgb_game_state == LIGHT_RGB_GAME_STATE_JUDGE)
        {
            uint8_t flash = (uint8_t)(175U + (LightRGB_Tri8((uint8_t)(light_rgb_phase * 28U)) >> 2U));
            for (uint8_t i = 0U; i < LIGHT_RGB_LED_COUNT; i++)
            {
                LightRGB_SetPortPixel(center_port, i, flash, flash, flash);
            }
        }
        else
        {
            for (uint8_t i = 0U; i < LIGHT_RGB_LED_COUNT; i++)
            {
                uint8_t wave = LightRGB_Tri8((uint8_t)(light_rgb_phase * 6U + i * 15U));
                uint8_t intensity = (uint8_t)(24U + (wave >> 3U));
                LightRGB_SetPortPixel(center_port, i, intensity, intensity, intensity);
            }
        }
    }
}

void LightRGB_Init(void)
{
    light_rgb_brightness = LIGHT_RGB_DEFAULT_BRIGHTNESS;
    LightRGB_Clear();
    memset(light_rgb_spi1_buf, 0, sizeof(light_rgb_spi1_buf));
    memset(light_rgb_spi2_buf, 0, sizeof(light_rgb_spi2_buf));
    memset(light_rgb_tim1_buf, 0, sizeof(light_rgb_tim1_buf));
    memset(light_rgb_tim2_buf, 0, sizeof(light_rgb_tim2_buf));
    memset(light_rgb_tim3_buf, 0, sizeof(light_rgb_tim3_buf));
    memset(light_rgb_tim5_buf, 0, sizeof(light_rgb_tim5_buf));
    memset(light_rgb_tim8_buf, 0, sizeof(light_rgb_tim8_buf));

    light_rgb_app_mode = LIGHT_RGB_APP_MODE_NOTE;
    light_rgb_active_note = 0U;
    light_rgb_active_lane = 0U;
    light_rgb_active_velocity = 0U;
    light_rgb_active_fill_count = 1U;
    light_rgb_mode0_anim_fill_current = 0U;
    light_rgb_mode0_anim_fill_target = 0U;
    light_rgb_mode0_anim_phase = 0U;
    light_rgb_mode0_anim_hold_count = 0U;
    light_rgb_mode0_speed_level = 3U;
    light_rgb_mode0_last_fill = 0U;
    light_rgb_mode0_note_interval_ms = 0U;
    light_rgb_mode0_last_note_tick = 0U;
    light_rgb_mode0_rng_seed = 0xA7U;
    light_rgb_note_group = 1U;
    light_rgb_mode0_energy = 45U;
    light_rgb_mode1_pulse = 80U;
    light_rgb_mode2_pulse = 0U;
    light_rgb_game_target_dir = 0U;
    light_rgb_game_state = LIGHT_RGB_GAME_STATE_READY;
    light_rgb_game_result = LIGHT_RGB_GAME_RESULT_NONE;
    light_rgb_game_progress = 0U;
    light_rgb_game_combo = 0U;
    light_rgb_phase = 0U;
    light_rgb_initialized = 1U;
}

void LightRGB_SetBrightness(uint8_t brightness)
{
    light_rgb_brightness = brightness;
}

uint8_t LightRGB_GetBrightness(void)
{
    return light_rgb_brightness;
}

void LightRGB_SetFixedStripColorMode(uint8_t enable)
{
    light_rgb_fixed_strip_color_mode = (enable == 0U) ? 0U : 1U;
}

uint8_t LightRGB_GetFixedStripColorMode(void)
{
    return light_rgb_fixed_strip_color_mode;
}

void LightRGB_SetPhysicalColorOrder(uint8_t p1_color,
                                    uint8_t p2_color,
                                    uint8_t p3_color,
                                    uint8_t p4_color,
                                    uint8_t p5_color,
                                    uint8_t p6_color,
                                    uint8_t p7_color)
{
    light_rgb_physical_color_order[0] = (uint8_t)(p1_color % 7U);
    light_rgb_physical_color_order[1] = (uint8_t)(p2_color % 7U);
    light_rgb_physical_color_order[2] = (uint8_t)(p3_color % 7U);
    light_rgb_physical_color_order[3] = (uint8_t)(p4_color % 7U);
    light_rgb_physical_color_order[4] = (uint8_t)(p5_color % 7U);
    light_rgb_physical_color_order[5] = (uint8_t)(p6_color % 7U);
    light_rgb_physical_color_order[6] = (uint8_t)(p7_color % 7U);
}

void LightRGB_Clear(void)
{
    memset(light_rgb_pixels, 0, sizeof(light_rgb_pixels));
}

void LightRGB_SetPixel(uint16_t index, uint8_t r, uint8_t g, uint8_t b)
{
    if (index >= LIGHT_RGB_LED_COUNT)
    {
        return;
    }

    for (uint8_t port = 0U; port < LIGHT_RGB_PORT_COUNT; port++)
    {
        LightRGB_SetPortPixel(port, index, r, g, b);
    }
}

void LightRGB_SetAll(uint8_t r, uint8_t g, uint8_t b)
{
    for (uint8_t port = 0U; port < LIGHT_RGB_PORT_COUNT; port++)
    {
        LightRGB_SetPortAll(port, r, g, b);
    }
}

HAL_StatusTypeDef LightRGB_Show(void)
{
    HAL_StatusTypeDef st1;
    HAL_StatusTypeDef st2;
    HAL_StatusTypeDef result = HAL_OK;

    if (light_rgb_tim_busy_mask != 0U)
    {
        light_rgb_busy_skip_count++;
        return HAL_BUSY;
    }

    LightRGB_BuildSpiBuffer(LIGHT_RGB_PORT_SPI1, light_rgb_spi1_buf);
    LightRGB_BuildSpiBuffer(LIGHT_RGB_PORT_SPI2, light_rgb_spi2_buf);
    LightRGB_BuildTimBuffer16(LIGHT_RGB_PORT_TIM1, light_rgb_tim1_buf);
    LightRGB_BuildTimBuffer32(LIGHT_RGB_PORT_TIM2, light_rgb_tim2_buf);
    LightRGB_BuildTimBuffer16(LIGHT_RGB_PORT_TIM3, light_rgb_tim3_buf);
    LightRGB_BuildTimBuffer32(LIGHT_RGB_PORT_TIM5, light_rgb_tim5_buf);
    LightRGB_BuildTimBuffer16(LIGHT_RGB_PORT_TIM8, light_rgb_tim8_buf);

    st1 = HAL_SPI_Transmit(&hspi1, light_rgb_spi1_buf, LIGHT_RGB_SPI_TX_LEN, 20U);
    light_rgb_spi1_last_hal_status = (uint32_t)st1;
    if (st1 == HAL_OK)
    {
        light_rgb_spi1_show_count++;
    }
    else
    {
        light_rgb_spi1_error_count++;
        result = st1;
    }

    st2 = HAL_SPI_Transmit(&hspi2, light_rgb_spi2_buf, LIGHT_RGB_SPI_TX_LEN, 20U);
    light_rgb_spi2_last_hal_status = (uint32_t)st2;
    if (st2 == HAL_OK)
    {
        light_rgb_spi2_show_count++;
    }
    else
    {
        light_rgb_spi2_error_count++;
        if (result == HAL_OK) { result = st2; }
    }

    if (LightRGB_StartTimDma16(&htim1, LIGHT_RGB_TIM_MASK_1, light_rgb_tim1_buf) != HAL_OK) { result = HAL_ERROR; }
    if (LightRGB_StartTimDma32(&htim2, LIGHT_RGB_TIM_MASK_2, light_rgb_tim2_buf) != HAL_OK) { result = HAL_ERROR; }
    if (LightRGB_StartTimDma16(&htim3, LIGHT_RGB_TIM_MASK_3, light_rgb_tim3_buf) != HAL_OK) { result = HAL_ERROR; }
    if (LightRGB_StartTimDma32(&htim5, LIGHT_RGB_TIM_MASK_5, light_rgb_tim5_buf) != HAL_OK) { result = HAL_ERROR; }
    if (LightRGB_StartTimDma16(&htim8, LIGHT_RGB_TIM_MASK_8, light_rgb_tim8_buf) != HAL_OK) { result = HAL_ERROR; }

    light_rgb_show_count++;
    return result;
}

void LightRGB_SetAppMode(uint8_t app_mode)
{
    uint8_t old_mode = light_rgb_app_mode;

    if (app_mode > LIGHT_RGB_APP_MODE_GAME)
    {
        app_mode = LIGHT_RGB_APP_MODE_NOTE;
    }

    light_rgb_app_mode = app_mode;

    /* Reset mode-local animation only when the mode actually changes.
     * This prevents repeated LightRGB_SetAppMode(1) calls from constantly
     * forcing music-mode LEDs to pulse before a hand gesture arrives.
     */
    if (old_mode == app_mode)
    {
        return;
    }

    if (app_mode == LIGHT_RGB_APP_MODE_NOTE)
    {
        light_rgb_mode0_energy = 0U;
        light_rgb_mode0_anim_fill_current = 0U;
        light_rgb_mode0_anim_fill_target = 0U;
        light_rgb_mode0_anim_phase = 0U;
        light_rgb_mode0_anim_hold_count = 0U;
    }
    else if (app_mode == LIGHT_RGB_APP_MODE_MUSIC)
    {
        light_rgb_mode1_pulse = 0U;
        light_rgb_mode1_anim_fill_current = 0U;
        light_rgb_mode1_anim_fill_target = 0U;
        light_rgb_mode1_anim_phase = 0U;
        light_rgb_mode1_anim_hold_count = 0U;
    }
    else if (app_mode == LIGHT_RGB_APP_MODE_GAME)
    {
        light_rgb_game_state = LIGHT_RGB_GAME_STATE_READY;
        light_rgb_game_result = LIGHT_RGB_GAME_RESULT_NONE;
        light_rgb_game_progress = 0U;
        light_rgb_mode2_pulse = 80U;
    }
}

void LightRGB_Mode0SetNoteGroup(uint8_t note_group)
{
    if (note_group == 2U)
    {
        light_rgb_note_group = 2U;
    }
    else
    {
        light_rgb_note_group = 1U;
    }

    /* Give the selected group a short low-energy refresh even before a note is played. */
    if (light_rgb_app_mode == LIGHT_RGB_APP_MODE_NOTE)
    {
        light_rgb_mode0_energy = 35U;
        light_rgb_mode0_anim_fill_current = 0U;
        light_rgb_mode0_anim_fill_target = 0U;
        light_rgb_mode0_anim_phase = 0U;
        light_rgb_mode0_anim_hold_count = 0U;
    }
}

void LightRGB_Mode0Note(uint8_t midi_note, uint8_t velocity)
{
    uint8_t fill;
    uint32_t now = HAL_GetTick();

    if (velocity > 127U)
    {
        velocity = 127U;
    }
    if (velocity < 20U)
    {
        velocity = 20U;
    }

    /* Show-oriented random fill. It does not use note interval, because MGC
     * gesture trigger timing is not precise enough to drive a stable stage effect.
     */
    light_rgb_mode0_rng_seed ^= (uint8_t)(midi_note + velocity + (uint8_t)now + (uint8_t)(now >> 8U));
    LightRGB_Mode0UpdateSpeedLevel(now);
    fill = LightRGB_Mode0ComputeFill(velocity);

    light_rgb_app_mode = LIGHT_RGB_APP_MODE_NOTE;
    light_rgb_active_note = midi_note;
    light_rgb_active_lane = LightRGB_NoteToLane(midi_note);
    light_rgb_active_velocity = velocity;
    light_rgb_active_fill_count = fill;

    if (light_rgb_mode0_anim_enable != 0U)
    {
        light_rgb_mode0_anim_fill_current = LightRGB_ComputeAnimStartFill(fill);
        light_rgb_mode0_anim_fill_target = fill;
        light_rgb_mode0_anim_phase = 1U;
        light_rgb_mode0_anim_hold_count = light_rgb_mode0_anim_hold_frames;
    }
    else
    {
        light_rgb_mode0_anim_fill_current = fill;
        light_rgb_mode0_anim_fill_target = fill;
        light_rgb_mode0_anim_phase = 0U;
        light_rgb_mode0_anim_hold_count = 0U;
    }

    light_rgb_mode0_energy = velocity;
    light_rgb_mode0_note_count++;
}

void LightRGB_Mode1Music(uint8_t midi_note, uint8_t music_index, uint8_t velocity)
{
    uint8_t fill;
    uint32_t now = HAL_GetTick();

    if (velocity > 127U)
    {
        velocity = 127U;
    }
    if (velocity < 20U)
    {
        velocity = 20U;
    }

    /* Music mode now behaves like Mode 0: no automatic pre-lighting.
     * A valid hand gesture calls this function, then the selected note strip
     * rises one LED at a time, holds briefly, and falls one LED at a time.
     */
    light_rgb_mode0_rng_seed ^= (uint8_t)(midi_note + velocity + music_index + (uint8_t)now + (uint8_t)(now >> 8U));
    fill = LightRGB_Mode0ComputeFill(velocity);
    light_rgb_mode1_last_fill = fill;

    light_rgb_app_mode = LIGHT_RGB_APP_MODE_MUSIC;
    light_rgb_music_note = midi_note;
    light_rgb_music_index = music_index;
    light_rgb_mode1_pulse = velocity;

    if (light_rgb_mode1_anim_enable != 0U)
    {
        light_rgb_mode1_anim_fill_current = LightRGB_ComputeAnimStartFill(fill);
        light_rgb_mode1_anim_fill_target = fill;
        light_rgb_mode1_anim_phase = 1U;
        light_rgb_mode1_anim_hold_count = light_rgb_mode1_anim_hold_frames;
    }
    else
    {
        light_rgb_mode1_anim_fill_current = fill;
        light_rgb_mode1_anim_fill_target = fill;
        light_rgb_mode1_anim_phase = 0U;
        light_rgb_mode1_anim_hold_count = 0U;
    }

    light_rgb_mode1_note_count++;
}

void LightRGB_Mode2Game(uint8_t target_dir, uint8_t state, uint8_t result, uint8_t progress, uint8_t combo)
{
    if (progress >= LIGHT_RGB_LED_COUNT)
    {
        progress = (uint8_t)(LIGHT_RGB_LED_COUNT - 1U);
    }

    light_rgb_app_mode = LIGHT_RGB_APP_MODE_GAME;
    light_rgb_game_target_dir = target_dir;
    light_rgb_game_state = state;
    light_rgb_game_result = result;
    light_rgb_game_progress = progress;
    light_rgb_game_combo = combo;
    light_rgb_mode2_pulse = 120U;
    light_rgb_mode2_update_count++;
}

void LightRGB_EffectTask(void)
{
    uint32_t now = HAL_GetTick();

    if (light_rgb_initialized == 0U)
    {
        return;
    }

    {
        uint32_t effect_period = LIGHT_RGB_EFFECT_PERIOD_MS;

        if (light_rgb_app_mode == LIGHT_RGB_APP_MODE_NOTE)
        {
            effect_period = (uint32_t)light_rgb_mode0_effect_period_ms;
            if (effect_period < 8U)
            {
                effect_period = 8U;
            }
            /* Fast stage motion: do not calculate the animation from a total target time.
             * The running speed is mainly set by rise/fall step count.
             * This cap only prevents LED refresh from becoming visually too slow.
             */
            if (effect_period > 20U)
            {
                effect_period = 20U;
            }
        }
        else if (light_rgb_app_mode == LIGHT_RGB_APP_MODE_MUSIC)
        {
            effect_period = (uint32_t)light_rgb_mode1_effect_period_ms;
            if (effect_period < 8U)
            {
                effect_period = 8U;
            }
            /* Fast stage motion: same policy as Mode 0.
             * The visual speed is controlled by step count, not by calculating total duration.
             */
            if (effect_period > 20U)
            {
                effect_period = 20U;
            }
        }

        if ((now - light_rgb_last_effect_tick) < effect_period)
        {
            return;
        }
    }
    light_rgb_last_effect_tick = now;

    light_rgb_phase++;
    light_rgb_color_phase = light_rgb_phase;

    if (light_rgb_app_mode == LIGHT_RGB_APP_MODE_MUSIC)
    {
        LightRGB_Mode1AnimTick();
        LightRGB_RenderMode1();
        if (light_rgb_mode1_pulse > 5U)
        {
            light_rgb_mode1_pulse = (uint8_t)(light_rgb_mode1_pulse - 5U);
        }
    }
    else if (light_rgb_app_mode == LIGHT_RGB_APP_MODE_GAME)
    {
        LightRGB_RenderMode2();
        if (light_rgb_mode2_pulse > 5U)
        {
            light_rgb_mode2_pulse = (uint8_t)(light_rgb_mode2_pulse - 5U);
        }
    }
    else
    {
        LightRGB_Mode0AnimTick();
        LightRGB_RenderMode0();
        if (light_rgb_mode0_energy > 3U)
        {
            light_rgb_mode0_energy = (uint8_t)(light_rgb_mode0_energy - 3U);
        }
    }

    if (LightRGB_Show() == HAL_OK)
    {
        light_rgb_effect_frame_count++;
    }
}

void LightRGB_TestOnce(void)
{
    LightRGB_SetFixedOrderColors();
    (void)LightRGB_Show();
    light_rgb_test_step = 0U;
    light_rgb_color_phase = 0U;
    light_rgb_last_test_tick = HAL_GetTick();
}

void LightRGB_TestTask(void)
{
    uint32_t now = HAL_GetTick();

    if ((now - light_rgb_last_test_tick) < LIGHT_RGB_TEST_PERIOD_MS)
    {
        return;
    }
    light_rgb_last_test_tick = now;

    LightRGB_SetFixedOrderColors();
    (void)LightRGB_Show();

    light_rgb_test_step = 0U;
    light_rgb_color_phase = 0U;
}

static void LightRGB_StopOneTim(TIM_HandleTypeDef *htim, uint32_t mask)
{
    (void)HAL_TIM_PWM_Stop_DMA(htim, TIM_CHANNEL_1);
    __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_1, 0U);
    light_rgb_tim_busy_mask &= ~mask;
}

void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM1)
    {
        LightRGB_StopOneTim(htim, LIGHT_RGB_TIM_MASK_1);
    }
    else if (htim->Instance == TIM2)
    {
        LightRGB_StopOneTim(htim, LIGHT_RGB_TIM_MASK_2);
    }
    else if (htim->Instance == TIM3)
    {
        LightRGB_StopOneTim(htim, LIGHT_RGB_TIM_MASK_3);
    }
    else if (htim->Instance == TIM5)
    {
        LightRGB_StopOneTim(htim, LIGHT_RGB_TIM_MASK_5);
    }
    else if (htim->Instance == TIM8)
    {
        LightRGB_StopOneTim(htim, LIGHT_RGB_TIM_MASK_8);
    }
}