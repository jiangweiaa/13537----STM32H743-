#ifndef __OLED_UI_H
#define __OLED_UI_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

/*
   Software-I2C OLED UI for 128x64 SSD1306 module.

   Current pin definition:
     OLED GND -> PD6
     OLED VCC -> PG12
     OLED SCL -> PD11
     OLED SDA -> PD12

   The driver configures these four GPIO pins by itself in OLED_UI_Init().
   No hardware I2C peripheral is used.
*/

#define OLED_UI_MODE_NOTE   0U
#define OLED_UI_MODE_MUSIC  1U
#define OLED_UI_MODE_GAME   2U

extern volatile uint8_t  oled_ui_present;
extern volatile uint8_t  oled_ui_status;
extern volatile uint32_t oled_ui_refresh_count;
extern volatile uint32_t oled_ui_ack_error_count;
extern volatile uint32_t oled_ui_last_refresh_tick;
extern volatile int8_t   oled_ui_scale_level;
extern volatile int8_t   oled_ui_recommended_scale_level;
extern volatile uint32_t oled_ui_scale_update_count;

void OLED_UI_Init(void);
void OLED_UI_Task(uint8_t app_mode,
                  uint8_t current_note,
                  uint8_t note_group,
                  uint8_t direction,
                  uint8_t music_note,
                  uint8_t music_index,
                  uint8_t music_selected,
                  uint32_t game_score);

void OLED_UI_ShowPAJSlide(uint8_t gesture,
                          uint8_t old_mode,
                          uint8_t new_mode,
                          uint8_t note_group,
                          uint8_t music_selected);

void OLED_UI_SetScaleInfo(int8_t current_level, int8_t recommended_level);

void OLED_UI_SetMusicTitle(uint8_t is_sd, const char *name);

void OLED_UI_SetMusicArrowQueue(uint8_t dir0,
                                uint8_t dir1,
                                uint8_t dir2,
                                uint8_t dir3);

void OLED_UI_SetGameInfo(uint32_t score,
                         uint8_t difficulty,
                         uint8_t source,
                         uint8_t song_index,
                         uint8_t target_dir,
                         uint8_t target_note,
                         uint16_t note_index,
                         uint8_t result,
                         uint8_t combo);

#ifdef __cplusplus
}
#endif

#endif /* __OLED_UI_H */