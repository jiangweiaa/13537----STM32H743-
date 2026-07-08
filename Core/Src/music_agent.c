#include "music_agent.h"

#include "fatfs.h"
#include <string.h>
#include <stdlib.h>
#include <ctype.h>

/*
 * Stage values:
 *   0 = idle
 *   1 = clear / start
 *   2 = f_mount
 *   3 = f_open
 *   4 = parse lines
 *   5 = close / validate
 *   6 = done
 */

volatile uint8_t  music_agent_loaded = 0U;
volatile uint8_t  music_agent_load_ok = 0U;
volatile uint8_t  music_agent_last_stage = 0U;
volatile uint32_t music_agent_last_error = 0U;
volatile uint32_t music_agent_load_count = 0U;
volatile uint32_t music_agent_line_count = 0U;
volatile uint32_t music_agent_valid_line_count = 0U;
volatile uint32_t music_agent_parse_error_count = 0U;
volatile uint32_t music_agent_normalize_count = 0U;
volatile uint16_t music_agent_note_count = 0U;
volatile uint16_t music_agent_bpm = 100U;
/* Recommended octave scale parsed from SD song header.
   -1 = LOW, 0 = MID, +1 = HIGH. Default: MID. */
volatile int8_t   music_agent_recommended_scale = 0;
volatile uint8_t  music_agent_recommended_scale_valid = 0U;
volatile char     music_agent_name[MUSIC_AGENT_NAME_SIZE];
volatile uint8_t  music_agent_note_preview[MUSIC_AGENT_PREVIEW_COUNT];
volatile uint16_t music_agent_duration_preview[MUSIC_AGENT_PREVIEW_COUNT];
volatile uint8_t  music_agent_velocity_preview[MUSIC_AGENT_PREVIEW_COUNT];

static MusicAgent_Note_t music_agent_notes[MUSIC_AGENT_MAX_NOTES];

static char *MusicAgent_SkipSpaces(char *s)
{
  while ((*s == ' ') || (*s == '\t'))
  {
    s++;
  }
  return s;
}


static void MusicAgent_SetNameFromText(const char *name)
{
  uint8_t i;
  uint8_t j = 0U;

  memset((void *)music_agent_name, 0, MUSIC_AGENT_NAME_SIZE);

  if (name == NULL)
  {
    strncpy((char *)music_agent_name, "SDSONG", MUSIC_AGENT_NAME_SIZE - 1U);
    return;
  }

  for (i = 0U; (i < (MUSIC_AGENT_NAME_SIZE - 1U)) && (name[i] != '\0'); i++)
  {
    char c = name[i];
    if ((c == '\r') || (c == '\n'))
    {
      break;
    }
    if ((c >= 'a') && (c <= 'z'))
    {
      c = (char)(c - 'a' + 'A');
    }
    if (((c >= 'A') && (c <= 'Z')) ||
        ((c >= '0') && (c <= '9')) ||
        (c == '_') || (c == '-') || (c == ' '))
    {
      music_agent_name[j++] = c;
      if (j >= (MUSIC_AGENT_NAME_SIZE - 1U))
      {
        break;
      }
    }
  }

  if (j == 0U)
  {
    strncpy((char *)music_agent_name, "SDSONG", MUSIC_AGENT_NAME_SIZE - 1U);
  }
}

static uint8_t MusicAgent_LineLooksLikeTitle(const char *p)
{
  if ((p == NULL) || (*p == '\0'))
  {
    return 0U;
  }

  if (((*p >= '0') && (*p <= '9')) || (*p == '#'))
  {
    return 0U;
  }

  if ((strncmp(p, "BPM=", 4U) == 0) ||
      (strncmp(p, "COUNT=", 6U) == 0) ||
      (strncmp(p, "NAME=", 5U) == 0) ||
      (strncmp(p, "RECSCALE=", 9U) == 0) ||
      (strncmp(p, "RECOCT=", 7U) == 0))
  {
    return 0U;
  }

  if (strchr(p, ',') != NULL)
  {
    return 0U;
  }

  return 1U;
}


static char MusicAgent_UpperChar(char c)
{
  if ((c >= 'a') && (c <= 'z'))
  {
    c = (char)(c - 'a' + 'A');
  }
  return c;
}

static uint8_t MusicAgent_TextEqualsIgnoreCase(const char *a, const char *b)
{
  if ((a == NULL) || (b == NULL))
  {
    return 0U;
  }

  while ((*a != '\0') && (*b != '\0'))
  {
    if (MusicAgent_UpperChar(*a) != MusicAgent_UpperChar(*b))
    {
      return 0U;
    }
    a++;
    b++;
  }

  return ((*a == '\0') && (*b == '\0')) ? 1U : 0U;
}

static uint8_t MusicAgent_ParseRecommendedScale(const char *text, int8_t *level)
{
  const char *p;

  if ((text == NULL) || (level == NULL))
  {
    return 0U;
  }

  p = text;
  while ((*p == ' ') || (*p == '\t'))
  {
    p++;
  }

  if ((*p == '+') || (*p == '-'))
  {
    char *endp;
    long v = strtol(p, &endp, 10);
    if (endp != p)
    {
      if (v < -1L)
      {
        v = -1L;
      }
      else if (v > 1L)
      {
        v = 1L;
      }
      *level = (int8_t)v;
      return 1U;
    }
  }

  if ((*p >= '0') && (*p <= '9'))
  {
    char *endp;
    long v = strtol(p, &endp, 10);
    if (endp != p)
    {
      if (v < -1L)
      {
        v = -1L;
      }
      else if (v > 1L)
      {
        v = 1L;
      }
      *level = (int8_t)v;
      return 1U;
    }
  }

  if ((MusicAgent_TextEqualsIgnoreCase(p, "LOW") != 0U) ||
      (MusicAgent_TextEqualsIgnoreCase(p, "L") != 0U))
  {
    *level = -1;
    return 1U;
  }

  if ((MusicAgent_TextEqualsIgnoreCase(p, "MID") != 0U) ||
      (MusicAgent_TextEqualsIgnoreCase(p, "M") != 0U) ||
      (MusicAgent_TextEqualsIgnoreCase(p, "NORMAL") != 0U) ||
      (MusicAgent_TextEqualsIgnoreCase(p, "DEFAULT") != 0U))
  {
    *level = 0;
    return 1U;
  }

  if ((MusicAgent_TextEqualsIgnoreCase(p, "HIGH") != 0U) ||
      (MusicAgent_TextEqualsIgnoreCase(p, "H") != 0U))
  {
    *level = 1;
    return 1U;
  }

  return 0U;
}

static void MusicAgent_StripLine(char *s)
{
  size_t n = strlen(s);
  while (n > 0U)
  {
    char c = s[n - 1U];
    if ((c == '\r') || (c == '\n') || (c == ' ') || (c == '\t'))
    {
      s[n - 1U] = '\0';
      n--;
    }
    else
    {
      break;
    }
  }
}

static uint8_t MusicAgent_NormalizeNote(uint8_t note)
{
  static const uint8_t supported[] = {60U, 62U, 64U, 65U, 67U, 69U, 71U, 72U, 74U};
  uint8_t i;
  uint8_t best = supported[0];
  uint8_t best_err = 255U;

  /* Fold nearby octaves into the playable range C4..D5. */
  while (note < 60U)
  {
    if (note > 115U)
    {
      break;
    }
    note = (uint8_t)(note + 12U);
  }
  while (note > 74U)
  {
    if (note < 12U)
    {
      break;
    }
    note = (uint8_t)(note - 12U);
  }

  for (i = 0U; i < (uint8_t)(sizeof(supported) / sizeof(supported[0])); i++)
  {
    uint8_t err = (note > supported[i]) ? (uint8_t)(note - supported[i]) : (uint8_t)(supported[i] - note);
    if (err < best_err)
    {
      best_err = err;
      best = supported[i];
    }
  }

  return best;
}

static uint16_t MusicAgent_ClampDuration(uint32_t duration_ms)
{
  if (duration_ms < MUSIC_AGENT_MIN_DURATION_MS)
  {
    duration_ms = MUSIC_AGENT_MIN_DURATION_MS;
  }
  if (duration_ms > MUSIC_AGENT_MAX_DURATION_MS)
  {
    duration_ms = MUSIC_AGENT_MAX_DURATION_MS;
  }
  return (uint16_t)duration_ms;
}

static uint8_t MusicAgent_ClampVelocity(uint32_t velocity)
{
  if (velocity == 0U)
  {
    velocity = MUSIC_AGENT_DEFAULT_VELOCITY;
  }
  if (velocity < 25U)
  {
    velocity = 25U;
  }
  if (velocity > 127U)
  {
    velocity = 127U;
  }
  return (uint8_t)velocity;
}

static void MusicAgent_UpdatePreview(void)
{
  uint8_t i;
  for (i = 0U; i < MUSIC_AGENT_PREVIEW_COUNT; i++)
  {
    if (i < music_agent_note_count)
    {
      music_agent_note_preview[i] = music_agent_notes[i].note;
      music_agent_duration_preview[i] = music_agent_notes[i].duration_ms;
      music_agent_velocity_preview[i] = music_agent_notes[i].velocity;
    }
    else
    {
      music_agent_note_preview[i] = 0U;
      music_agent_duration_preview[i] = 0U;
      music_agent_velocity_preview[i] = 0U;
    }
  }
}

static uint8_t MusicAgent_ParseNoteLine(char *line)
{
  char *p;
  char *endp;
  uint32_t note_raw;
  uint32_t duration_raw;
  uint32_t velocity_raw;
  uint8_t note_norm;

  p = MusicAgent_SkipSpaces(line);
  if ((*p < '0') || (*p > '9'))
  {
    return 0U;
  }

  note_raw = strtoul(p, &endp, 10);
  if ((endp == p) || (*endp != ','))
  {
    return 0U;
  }

  p = endp + 1;
  duration_raw = strtoul(p, &endp, 10);
  if ((endp == p) || (*endp != ','))
  {
    return 0U;
  }

  p = endp + 1;
  velocity_raw = strtoul(p, &endp, 10);
  if (endp == p)
  {
    return 0U;
  }

  if ((note_raw == 0U) || (note_raw > 127U))
  {
    return 0U;
  }

  if (music_agent_note_count >= MUSIC_AGENT_MAX_NOTES)
  {
    return 1U;
  }

  note_norm = MusicAgent_NormalizeNote((uint8_t)note_raw);
  if (note_norm != (uint8_t)note_raw)
  {
    music_agent_normalize_count++;
  }

  music_agent_notes[music_agent_note_count].note = note_norm;
  music_agent_notes[music_agent_note_count].duration_ms = MusicAgent_ClampDuration(duration_raw);
  music_agent_notes[music_agent_note_count].velocity = MusicAgent_ClampVelocity(velocity_raw);
  music_agent_note_count++;
  music_agent_valid_line_count++;

  return 1U;
}

void MusicAgent_Clear(void)
{
  uint16_t i;

  music_agent_loaded = 0U;
  music_agent_load_ok = 0U;
  music_agent_last_stage = 0U;
  music_agent_last_error = 0U;
  music_agent_line_count = 0U;
  music_agent_valid_line_count = 0U;
  music_agent_parse_error_count = 0U;
  music_agent_normalize_count = 0U;
  music_agent_note_count = 0U;
  music_agent_bpm = 100U;
  music_agent_recommended_scale = 0;
  music_agent_recommended_scale_valid = 0U;

  memset((void *)music_agent_name, 0, MUSIC_AGENT_NAME_SIZE);
  strncpy((char *)music_agent_name, "SDSONG", MUSIC_AGENT_NAME_SIZE - 1U);

  for (i = 0U; i < MUSIC_AGENT_MAX_NOTES; i++)
  {
    music_agent_notes[i].note = 0U;
    music_agent_notes[i].duration_ms = MUSIC_AGENT_DEFAULT_DURATION_MS;
    music_agent_notes[i].velocity = MUSIC_AGENT_DEFAULT_VELOCITY;
  }

  MusicAgent_UpdatePreview();
}

uint8_t MusicAgent_LoadSong(const char *path)
{
  FIL file;
  FRESULT fr;
  char line[96];
  char *p;
  uint8_t name_locked = 0U;

  music_agent_load_count++;
  MusicAgent_Clear();
  music_agent_last_stage = 1U;

  music_agent_last_stage = 2U;
  fr = f_mount(&SDFatFS, (TCHAR const *)SDPath, 1U);
  music_agent_last_error = (uint32_t)fr;
  if (fr != FR_OK)
  {
    return 0U;
  }

  music_agent_last_stage = 3U;
  fr = f_open(&file, path, FA_READ);
  music_agent_last_error = (uint32_t)fr;
  if (fr != FR_OK)
  {
    return 0U;
  }

  music_agent_last_stage = 4U;
  while (f_gets(line, sizeof(line), &file) != NULL)
  {
    music_agent_line_count++;
    MusicAgent_StripLine(line);
    p = MusicAgent_SkipSpaces(line);

    if ((*p == '\0') || (*p == '#'))
    {
      continue;
    }

    if (strncmp(p, "NAME=", 5U) == 0)
    {
      MusicAgent_SetNameFromText(p + 5U);
      name_locked = 1U;
      continue;
    }

    if (strncmp(p, "RECSCALE=", 9U) == 0)
    {
      int8_t rec_level;
      if (MusicAgent_ParseRecommendedScale(p + 9U, &rec_level) != 0U)
      {
        music_agent_recommended_scale = rec_level;
        music_agent_recommended_scale_valid = 1U;
      }
      continue;
    }

    if (strncmp(p, "RECOCT=", 7U) == 0)
    {
      int8_t rec_level;
      if (MusicAgent_ParseRecommendedScale(p + 7U, &rec_level) != 0U)
      {
        music_agent_recommended_scale = rec_level;
        music_agent_recommended_scale_valid = 1U;
      }
      continue;
    }

    if ((name_locked == 0U) && (music_agent_valid_line_count == 0U) &&
        (MusicAgent_LineLooksLikeTitle(p) != 0U))
    {
      MusicAgent_SetNameFromText(p);
      name_locked = 1U;
      continue;
    }

    if (strncmp(p, "BPM=", 4U) == 0)
    {
      uint32_t bpm = strtoul(p + 4U, NULL, 10);
      if ((bpm >= 40U) && (bpm <= 240U))
      {
        music_agent_bpm = (uint16_t)bpm;
      }
      continue;
    }

    if (strncmp(p, "COUNT=", 6U) == 0)
    {
      /* COUNT is informative. The parser trusts valid note rows instead. */
      continue;
    }

    if (MusicAgent_ParseNoteLine(p) == 0U)
    {
      music_agent_parse_error_count++;
    }
  }

  (void)f_close(&file);

  music_agent_last_stage = 5U;
  MusicAgent_UpdatePreview();

  if (music_agent_note_count == 0U)
  {
    music_agent_last_error = 100U; /* no valid note rows */
    return 0U;
  }

  music_agent_loaded = 1U;
  music_agent_load_ok = 1U;
  music_agent_last_error = 0U;
  music_agent_last_stage = 6U;
  return 1U;
}

const char *MusicAgent_GetName(void)
{
  return (const char *)music_agent_name;
}

int8_t MusicAgent_GetRecommendedScaleLevel(void)
{
  if (music_agent_recommended_scale < -1)
  {
    return -1;
  }
  if (music_agent_recommended_scale > 1)
  {
    return 1;
  }
  return music_agent_recommended_scale;
}

uint8_t MusicAgent_GetRecommendedScaleValid(void)
{
  return music_agent_recommended_scale_valid;
}

uint8_t MusicAgent_IsLoaded(void)
{
  return music_agent_loaded;
}

uint16_t MusicAgent_GetNoteCount(void)
{
  return music_agent_note_count;
}

uint8_t MusicAgent_GetNote(uint16_t index)
{
  if ((music_agent_loaded == 0U) || (music_agent_note_count == 0U))
  {
    return 0U;
  }

  while (index >= music_agent_note_count)
  {
    index = (uint16_t)(index - music_agent_note_count);
  }

  return music_agent_notes[index].note;
}

uint16_t MusicAgent_GetDurationMs(uint16_t index)
{
  if ((music_agent_loaded == 0U) || (music_agent_note_count == 0U))
  {
    return MUSIC_AGENT_DEFAULT_DURATION_MS;
  }

  while (index >= music_agent_note_count)
  {
    index = (uint16_t)(index - music_agent_note_count);
  }

  return music_agent_notes[index].duration_ms;
}

uint8_t MusicAgent_GetVelocity(uint16_t index)
{
  if ((music_agent_loaded == 0U) || (music_agent_note_count == 0U))
  {
    return MUSIC_AGENT_DEFAULT_VELOCITY;
  }

  while (index >= music_agent_note_count)
  {
    index = (uint16_t)(index - music_agent_note_count);
  }

  return music_agent_notes[index].velocity;
}