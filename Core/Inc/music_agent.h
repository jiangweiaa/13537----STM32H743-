#ifndef __MUSIC_AGENT_H__
#define __MUSIC_AGENT_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

#define MUSIC_AGENT_MAX_NOTES            128U
#define MUSIC_AGENT_NAME_SIZE            32U
#define MUSIC_AGENT_PREVIEW_COUNT        8U

#define MUSIC_AGENT_MIN_DURATION_MS      80U
#define MUSIC_AGENT_MAX_DURATION_MS      2000U
#define MUSIC_AGENT_DEFAULT_DURATION_MS  350U
#define MUSIC_AGENT_DEFAULT_VELOCITY     100U

typedef struct
{
  uint8_t  note;
  uint16_t duration_ms;
  uint8_t  velocity;
} MusicAgent_Note_t;

extern volatile uint8_t  music_agent_loaded;
extern volatile uint8_t  music_agent_load_ok;
extern volatile uint8_t  music_agent_last_stage;
extern volatile uint32_t music_agent_last_error;
extern volatile uint32_t music_agent_load_count;
extern volatile uint32_t music_agent_line_count;
extern volatile uint32_t music_agent_valid_line_count;
extern volatile uint32_t music_agent_parse_error_count;
extern volatile uint32_t music_agent_normalize_count;
extern volatile uint16_t music_agent_note_count;
extern volatile uint16_t music_agent_bpm;
extern volatile int8_t   music_agent_recommended_scale;
extern volatile uint8_t  music_agent_recommended_scale_valid;
extern volatile char     music_agent_name[MUSIC_AGENT_NAME_SIZE];
extern volatile uint8_t  music_agent_note_preview[MUSIC_AGENT_PREVIEW_COUNT];
extern volatile uint16_t music_agent_duration_preview[MUSIC_AGENT_PREVIEW_COUNT];
extern volatile uint8_t  music_agent_velocity_preview[MUSIC_AGENT_PREVIEW_COUNT];

void MusicAgent_Clear(void);
uint8_t MusicAgent_LoadSong(const char *path);
const char *MusicAgent_GetName(void);
int8_t MusicAgent_GetRecommendedScaleLevel(void);
uint8_t MusicAgent_GetRecommendedScaleValid(void);
uint8_t MusicAgent_IsLoaded(void);
uint16_t MusicAgent_GetNoteCount(void);
uint8_t MusicAgent_GetNote(uint16_t index);
uint16_t MusicAgent_GetDurationMs(uint16_t index);
uint8_t MusicAgent_GetVelocity(uint16_t index);

#ifdef __cplusplus
}
#endif

#endif /* __MUSIC_AGENT_H__ */