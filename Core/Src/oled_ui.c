#include "oled_ui.h"

#include <stdint.h>
#include <string.h>

/* ===================== User parameters ===================== */

#define OLED_I2C_ADDR_7BIT          0x3CU

#define OLED_WIDTH                  128U
#define OLED_HEIGHT                 64U
#define OLED_PAGE_COUNT             8U
#define OLED_BUFFER_SIZE            1024U

/* Do not refresh too fast. Full-frame software I2C refresh costs CPU time. */
#define OLED_UI_REFRESH_MS          200U

/* Smooth slide tuning.
   Lower delay loop makes software I2C faster. If your OLED flickers or loses
   data, increase OLED_I2C_DELAY_LOOP to 10~14. */
#define OLED_I2C_DELAY_LOOP         4U
#define OLED_SLIDE_FRAME_COUNT      7U
#define OLED_SLIDE_FRAME_DELAY_MS   0U
#define OLED_SLIDE_FRAME_INTERVAL_MS  26U

/* During MODE:1/MODE:2 digit slide, update only the digit window instead of
   pushing all 1024 bytes. This greatly reduces the time that software-I2C
   occupies the CPU, so MIDI and MGC sampling are less likely to stutter. */
#define OLED_GROUP_DIGIT_PARTIAL_UPDATE_ENABLE  1U
#define OLED_GROUP_DIGIT_UPDATE_PAD_X           2U
#define OLED_GROUP_DIGIT_UPDATE_PAD_Y           4U

/* Mode-1 right-side arrow queue. It shows the current required direction and
   the next three directions as icons. When the score advances, the column
   scrolls upward without blocking the main loop. */
#define OLED_MUSIC_ARROW_QUEUE_LEN             4U
#define OLED_MUSIC_TITLE_SIZE                  18U
#define OLED_MUSIC_ARROW_COL_X                 103U
#define OLED_MUSIC_ARROW_COL_Y                 14U
#define OLED_MUSIC_ARROW_COL_W                 24U
#define OLED_MUSIC_ARROW_ROW_H                 10U
#define OLED_MUSIC_ARROW_ICON_X                111U
#define OLED_MUSIC_ARROW_FRAME_COUNT           4U
#define OLED_MUSIC_ARROW_FRAME_INTERVAL_MS     48U

#define OLED_SLIDE_TYPE_NONE          0U
#define OLED_SLIDE_TYPE_PAGE          1U
#define OLED_SLIDE_TYPE_GROUP_DIGIT   2U

/* Mode-0 note-group switch: only slide the small digit after "MODE:".
   The slide is clipped inside the digit window, so the digit will not pass
   through the label text while entering or leaving. */
#define OLED_MODE0_GROUP_LABEL_X      78U
#define OLED_MODE0_GROUP_VALUE_X      112U
#define OLED_MODE0_GROUP_DIGIT_X      110U
#define OLED_MODE0_GROUP_DIGIT_Y      26U
#define OLED_MODE0_GROUP_DIGIT_W      16U
#define OLED_MODE0_GROUP_DIGIT_H      14U

#define OLED_GND_GPIO_Port          GPIOD
#define OLED_GND_Pin                GPIO_PIN_6
#define OLED_VCC_GPIO_Port          GPIOG
#define OLED_VCC_Pin                GPIO_PIN_12
#define OLED_SCL_GPIO_Port          GPIOD
#define OLED_SCL_Pin                GPIO_PIN_11
#define OLED_SDA_GPIO_Port          GPIOD
#define OLED_SDA_Pin                GPIO_PIN_12

/* ===================== Watch variables ===================== */

volatile uint8_t  oled_ui_present = 0U;
volatile uint8_t  oled_ui_status = 0xFFU;
volatile uint32_t oled_ui_refresh_count = 0U;
volatile uint32_t oled_ui_ack_error_count = 0U;
volatile uint32_t oled_ui_last_refresh_tick = 0U;
volatile uint32_t oled_ui_group_local_slide_count = 0U;
volatile uint8_t  oled_ui_group_local_slide_last_gesture = 0U;
volatile uint8_t  oled_ui_slide_active = 0U;
volatile uint8_t  oled_ui_slide_type = 0U;
volatile uint8_t  oled_ui_slide_frame = 0U;
volatile uint8_t  oled_ui_slide_gesture = 0U;
volatile uint32_t oled_ui_slide_start_count = 0U;
volatile uint32_t oled_ui_slide_finish_count = 0U;
volatile uint32_t oled_ui_partial_refresh_count = 0U;
volatile uint32_t oled_ui_music_arrow_update_count = 0U;
volatile uint32_t oled_ui_music_arrow_slide_count = 0U;
volatile uint8_t  oled_ui_music_arrow_active = 0U;
volatile int8_t   oled_ui_scale_level = 0;
volatile int8_t   oled_ui_recommended_scale_level = 0;
volatile uint32_t oled_ui_scale_update_count = 0U;
volatile uint32_t oled_ui_game_info_update_count = 0U;
volatile uint8_t  oled_ui_game_difficulty = 1U;
volatile uint8_t  oled_ui_game_source = 0U;
volatile uint8_t  oled_ui_game_song_index = 0U;
volatile uint8_t  oled_ui_game_target_dir = 0U;
volatile uint8_t  oled_ui_game_target_note = 0U;
volatile uint16_t oled_ui_game_note_index = 0U;
volatile uint8_t  oled_ui_game_result = 0U;
volatile uint8_t  oled_ui_game_combo = 0U;

/* ===================== Local variables ===================== */

static uint8_t oled_buffer[OLED_BUFFER_SIZE];
static uint8_t oled_last_mode = 0xFFU;
static uint8_t oled_last_note = 0xFFU;
static uint8_t oled_last_note_group = 0xFFU;
static uint8_t oled_last_dir = 0xFFU;
static uint8_t oled_last_music_note = 0xFFU;
static uint8_t oled_last_music_index = 0xFFU;
static uint8_t oled_last_music_selected = 0xFFU;
static uint32_t oled_last_score = 0xFFFFFFFFUL;
static uint8_t oled_last_game_difficulty = 0xFFU;
static uint8_t oled_last_game_source = 0xFFU;
static uint8_t oled_last_game_song_index = 0xFFU;
static uint8_t oled_last_game_target_dir = 0xFFU;
static uint8_t oled_last_game_target_note = 0xFFU;
static uint16_t oled_last_game_note_index = 0xFFFFU;
static uint8_t oled_last_game_result = 0xFFU;
static uint8_t oled_last_game_combo = 0xFFU;
static int8_t oled_last_scale_level = 127;
static int8_t oled_last_recommended_scale_level = 127;
static char oled_music_title[OLED_MUSIC_TITLE_SIZE] = "ROM:DANGO";

static uint8_t oled_music_arrow_queue[OLED_MUSIC_ARROW_QUEUE_LEN] = {0U, 0U, 0U, 0U};
static uint8_t oled_music_arrow_old_queue[OLED_MUSIC_ARROW_QUEUE_LEN] = {0U, 0U, 0U, 0U};
static uint8_t oled_music_arrow_anim_active = 0U;
static uint8_t oled_music_arrow_anim_frame = 0U;
static uint32_t oled_music_arrow_next_tick = 0U;

/* Page-slide animation buffers.
   They are used only when PAJ changes mode/group/music, so PAJ no longer shows
   an extra intermediate screen; it behaves like a sliding page transition. */
static uint8_t oled_slide_old_buffer[OLED_BUFFER_SIZE];
static uint8_t oled_slide_new_buffer[OLED_BUFFER_SIZE];

/* Non-blocking slide state.
   OLED_UI_ShowPAJSlide() only starts the animation. OLED_UI_Task() advances
   one frame each call, so the main loop can still read MGC3130, update lights,
   and service the synth while the OLED is sliding. */
static uint8_t oled_anim_active = 0U;
static uint8_t oled_anim_type = OLED_SLIDE_TYPE_NONE;
static uint8_t oled_anim_gesture = 0U;
static uint8_t oled_anim_frame = 0U;
static uint8_t oled_anim_frame_count = OLED_SLIDE_FRAME_COUNT;
static uint32_t oled_anim_next_tick = 0U;

static uint8_t oled_anim_final_mode = 0U;
static uint8_t oled_anim_final_note = 0U;
static uint8_t oled_anim_final_group = 0U;
static uint8_t oled_anim_final_dir = 0U;
static uint8_t oled_anim_final_music_note = 0U;
static uint8_t oled_anim_final_music_index = 0U;
static uint8_t oled_anim_final_music_selected = 0U;
static uint32_t oled_anim_final_score = 0UL;

/* ===================== Low-level GPIO / software I2C ===================== */

static void OLED_I2C_Delay(void)
{
  volatile uint32_t i;

  /* Small delay for software-I2C edge spacing. Increase if OLED is unstable. */
  for (i = 0U; i < OLED_I2C_DELAY_LOOP; i++)
  {
    __NOP();
  }
}

static void OLED_SCL_H(void)
{
  HAL_GPIO_WritePin(OLED_SCL_GPIO_Port, OLED_SCL_Pin, GPIO_PIN_SET);
}

static void OLED_SCL_L(void)
{
  HAL_GPIO_WritePin(OLED_SCL_GPIO_Port, OLED_SCL_Pin, GPIO_PIN_RESET);
}

static void OLED_SDA_H(void)
{
  HAL_GPIO_WritePin(OLED_SDA_GPIO_Port, OLED_SDA_Pin, GPIO_PIN_SET);
}

static void OLED_SDA_L(void)
{
  HAL_GPIO_WritePin(OLED_SDA_GPIO_Port, OLED_SDA_Pin, GPIO_PIN_RESET);
}

static uint8_t OLED_SDA_Read(void)
{
  return (HAL_GPIO_ReadPin(OLED_SDA_GPIO_Port, OLED_SDA_Pin) == GPIO_PIN_SET) ? 1U : 0U;
}

static void OLED_I2C_Start(void)
{
  OLED_SDA_H();
  OLED_SCL_H();
  OLED_I2C_Delay();
  OLED_SDA_L();
  OLED_I2C_Delay();
  OLED_SCL_L();
  OLED_I2C_Delay();
}

static void OLED_I2C_Stop(void)
{
  OLED_SDA_L();
  OLED_I2C_Delay();
  OLED_SCL_H();
  OLED_I2C_Delay();
  OLED_SDA_H();
  OLED_I2C_Delay();
}

static uint8_t OLED_I2C_WriteByte(uint8_t data)
{
  uint8_t i;
  uint8_t ack;

  for (i = 0U; i < 8U; i++)
  {
    if ((data & 0x80U) != 0U)
    {
      OLED_SDA_H();
    }
    else
    {
      OLED_SDA_L();
    }

    OLED_I2C_Delay();
    OLED_SCL_H();
    OLED_I2C_Delay();
    OLED_SCL_L();
    OLED_I2C_Delay();

    data <<= 1U;
  }

  /* ACK bit: release SDA, then slave pulls it low. */
  OLED_SDA_H();
  OLED_I2C_Delay();
  OLED_SCL_H();
  OLED_I2C_Delay();
  ack = (OLED_SDA_Read() == 0U) ? 1U : 0U;
  OLED_SCL_L();
  OLED_I2C_Delay();

  if (ack == 0U)
  {
    oled_ui_ack_error_count++;
  }

  return ack;
}

static uint8_t OLED_WriteCommand(uint8_t cmd)
{
  uint8_t ok = 1U;

  OLED_I2C_Start();
  ok &= OLED_I2C_WriteByte((uint8_t)(OLED_I2C_ADDR_7BIT << 1U));
  ok &= OLED_I2C_WriteByte(0x00U);
  ok &= OLED_I2C_WriteByte(cmd);
  OLED_I2C_Stop();

  return ok;
}

static uint8_t OLED_WriteDataBlock(const uint8_t *data, uint16_t len)
{
  uint16_t i;
  uint8_t ok = 1U;

  OLED_I2C_Start();
  ok &= OLED_I2C_WriteByte((uint8_t)(OLED_I2C_ADDR_7BIT << 1U));
  ok &= OLED_I2C_WriteByte(0x40U);

  for (i = 0U; i < len; i++)
  {
    ok &= OLED_I2C_WriteByte(data[i]);
  }

  OLED_I2C_Stop();

  return ok;
}

static uint8_t OLED_TestAddress(void)
{
  uint8_t ok;

  OLED_I2C_Start();
  ok = OLED_I2C_WriteByte((uint8_t)(OLED_I2C_ADDR_7BIT << 1U));
  OLED_I2C_Stop();

  return ok;
}

/* ===================== SSD1306 basic functions ===================== */

static void OLED_ClearBuffer(void)
{
  memset(oled_buffer, 0, sizeof(oled_buffer));
}

static void OLED_SetPixel(uint8_t x, uint8_t y, uint8_t on)
{
  uint16_t index;
  uint8_t mask;

  if ((x >= OLED_WIDTH) || (y >= OLED_HEIGHT))
  {
    return;
  }

  index = (uint16_t)x + ((uint16_t)(y >> 3U) * OLED_WIDTH);
  mask = (uint8_t)(1U << (y & 0x07U));

  if (on != 0U)
  {
    oled_buffer[index] |= mask;
  }
  else
  {
    oled_buffer[index] &= (uint8_t)(~mask);
  }
}

static void OLED_SetPixelClipped(int16_t x, int16_t y)
{
  if ((x >= 0) && (y >= 0) && (x < (int16_t)OLED_WIDTH) && (y < (int16_t)OLED_HEIGHT))
  {
    OLED_SetPixel((uint8_t)x, (uint8_t)y, 1U);
  }
}


static void OLED_DrawHLine(uint8_t x, uint8_t y, uint8_t w)
{
  uint8_t i;

  for (i = 0U; i < w; i++)
  {
    OLED_SetPixel((uint8_t)(x + i), y, 1U);
  }
}

static void OLED_DrawVLine(uint8_t x, uint8_t y, uint8_t h)
{
  uint8_t i;

  for (i = 0U; i < h; i++)
  {
    OLED_SetPixel(x, (uint8_t)(y + i), 1U);
  }
}

static void OLED_DrawRect(uint8_t x, uint8_t y, uint8_t w, uint8_t h)
{
  if ((w == 0U) || (h == 0U))
  {
    return;
  }

  OLED_DrawHLine(x, y, w);
  OLED_DrawHLine(x, (uint8_t)(y + h - 1U), w);
  OLED_DrawVLine(x, y, h);
  OLED_DrawVLine((uint8_t)(x + w - 1U), y, h);
}

static void OLED_FillRect(uint8_t x, uint8_t y, uint8_t w, uint8_t h)
{
  uint8_t yy;

  for (yy = 0U; yy < h; yy++)
  {
    OLED_DrawHLine(x, (uint8_t)(y + yy), w);
  }
}

static uint8_t OLED_UpdateScreen(void)
{
  uint8_t page;
  uint8_t ok = 1U;

  for (page = 0U; page < OLED_PAGE_COUNT; page++)
  {
    ok &= OLED_WriteCommand((uint8_t)(0xB0U + page));
    ok &= OLED_WriteCommand(0x00U);
    ok &= OLED_WriteCommand(0x10U);
    ok &= OLED_WriteDataBlock(&oled_buffer[(uint16_t)page * OLED_WIDTH], OLED_WIDTH);
  }

  return ok;
}

static uint8_t OLED_UpdateArea(uint8_t x, uint8_t y, uint8_t w, uint8_t h)
{
  uint8_t page;
  uint8_t page_start;
  uint8_t page_end;
  uint8_t ok = 1U;

  if ((w == 0U) || (h == 0U))
  {
    return 1U;
  }

  if (x >= OLED_WIDTH)
  {
    return 1U;
  }
  if (y >= OLED_HEIGHT)
  {
    return 1U;
  }

  if (((uint16_t)x + (uint16_t)w) > OLED_WIDTH)
  {
    w = (uint8_t)(OLED_WIDTH - x);
  }
  if (((uint16_t)y + (uint16_t)h) > OLED_HEIGHT)
  {
    h = (uint8_t)(OLED_HEIGHT - y);
  }

  page_start = (uint8_t)(y >> 3U);
  page_end = (uint8_t)((uint8_t)(y + h - 1U) >> 3U);

  for (page = page_start; page <= page_end; page++)
  {
    ok &= OLED_WriteCommand((uint8_t)(0xB0U + page));
    ok &= OLED_WriteCommand((uint8_t)(0x00U | (x & 0x0FU)));
    ok &= OLED_WriteCommand((uint8_t)(0x10U | ((x >> 4U) & 0x0FU)));
    ok &= OLED_WriteDataBlock(&oled_buffer[(uint16_t)page * OLED_WIDTH + x], w);
  }

  return ok;
}

/* ===================== Minimal 5x7 ASCII font ===================== */

static void OLED_GetGlyph(char c, uint8_t glyph[5])
{
  uint8_t i;

  for (i = 0U; i < 5U; i++)
  {
    glyph[i] = 0x00U;
  }

  if ((c >= 'a') && (c <= 'z'))
  {
    c = (char)(c - 'a' + 'A');
  }

  switch (c)
  {
    case ' ': glyph[0]=0x00; glyph[1]=0x00; glyph[2]=0x00; glyph[3]=0x00; glyph[4]=0x00; break;
    case '-': glyph[0]=0x08; glyph[1]=0x08; glyph[2]=0x08; glyph[3]=0x08; glyph[4]=0x08; break;
    case ':': glyph[0]=0x00; glyph[1]=0x36; glyph[2]=0x36; glyph[3]=0x00; glyph[4]=0x00; break;
    case '/': glyph[0]=0x20; glyph[1]=0x10; glyph[2]=0x08; glyph[3]=0x04; glyph[4]=0x02; break;
    case '#': glyph[0]=0x14; glyph[1]=0x7F; glyph[2]=0x14; glyph[3]=0x7F; glyph[4]=0x14; break;
    case '.': glyph[0]=0x00; glyph[1]=0x60; glyph[2]=0x60; glyph[3]=0x00; glyph[4]=0x00; break;

    case '0': glyph[0]=0x3E; glyph[1]=0x51; glyph[2]=0x49; glyph[3]=0x45; glyph[4]=0x3E; break;
    case '1': glyph[0]=0x00; glyph[1]=0x42; glyph[2]=0x7F; glyph[3]=0x40; glyph[4]=0x00; break;
    case '2': glyph[0]=0x42; glyph[1]=0x61; glyph[2]=0x51; glyph[3]=0x49; glyph[4]=0x46; break;
    case '3': glyph[0]=0x21; glyph[1]=0x41; glyph[2]=0x45; glyph[3]=0x4B; glyph[4]=0x31; break;
    case '4': glyph[0]=0x18; glyph[1]=0x14; glyph[2]=0x12; glyph[3]=0x7F; glyph[4]=0x10; break;
    case '5': glyph[0]=0x27; glyph[1]=0x45; glyph[2]=0x45; glyph[3]=0x45; glyph[4]=0x39; break;
    case '6': glyph[0]=0x3C; glyph[1]=0x4A; glyph[2]=0x49; glyph[3]=0x49; glyph[4]=0x30; break;
    case '7': glyph[0]=0x01; glyph[1]=0x71; glyph[2]=0x09; glyph[3]=0x05; glyph[4]=0x03; break;
    case '8': glyph[0]=0x36; glyph[1]=0x49; glyph[2]=0x49; glyph[3]=0x49; glyph[4]=0x36; break;
    case '9': glyph[0]=0x06; glyph[1]=0x49; glyph[2]=0x49; glyph[3]=0x29; glyph[4]=0x1E; break;

    case 'A': glyph[0]=0x7E; glyph[1]=0x11; glyph[2]=0x11; glyph[3]=0x11; glyph[4]=0x7E; break;
    case 'B': glyph[0]=0x7F; glyph[1]=0x49; glyph[2]=0x49; glyph[3]=0x49; glyph[4]=0x36; break;
    case 'C': glyph[0]=0x3E; glyph[1]=0x41; glyph[2]=0x41; glyph[3]=0x41; glyph[4]=0x22; break;
    case 'D': glyph[0]=0x7F; glyph[1]=0x41; glyph[2]=0x41; glyph[3]=0x22; glyph[4]=0x1C; break;
    case 'E': glyph[0]=0x7F; glyph[1]=0x49; glyph[2]=0x49; glyph[3]=0x49; glyph[4]=0x41; break;
    case 'F': glyph[0]=0x7F; glyph[1]=0x09; glyph[2]=0x09; glyph[3]=0x09; glyph[4]=0x01; break;
    case 'G': glyph[0]=0x3E; glyph[1]=0x41; glyph[2]=0x49; glyph[3]=0x49; glyph[4]=0x7A; break;
    case 'H': glyph[0]=0x7F; glyph[1]=0x08; glyph[2]=0x08; glyph[3]=0x08; glyph[4]=0x7F; break;
    case 'I': glyph[0]=0x00; glyph[1]=0x41; glyph[2]=0x7F; glyph[3]=0x41; glyph[4]=0x00; break;
    case 'J': glyph[0]=0x20; glyph[1]=0x40; glyph[2]=0x41; glyph[3]=0x3F; glyph[4]=0x01; break;
    case 'K': glyph[0]=0x7F; glyph[1]=0x08; glyph[2]=0x14; glyph[3]=0x22; glyph[4]=0x41; break;
    case 'L': glyph[0]=0x7F; glyph[1]=0x40; glyph[2]=0x40; glyph[3]=0x40; glyph[4]=0x40; break;
    case 'M': glyph[0]=0x7F; glyph[1]=0x02; glyph[2]=0x0C; glyph[3]=0x02; glyph[4]=0x7F; break;
    case 'N': glyph[0]=0x7F; glyph[1]=0x04; glyph[2]=0x08; glyph[3]=0x10; glyph[4]=0x7F; break;
    case 'O': glyph[0]=0x3E; glyph[1]=0x41; glyph[2]=0x41; glyph[3]=0x41; glyph[4]=0x3E; break;
    case 'P': glyph[0]=0x7F; glyph[1]=0x09; glyph[2]=0x09; glyph[3]=0x09; glyph[4]=0x06; break;
    case 'Q': glyph[0]=0x3E; glyph[1]=0x41; glyph[2]=0x51; glyph[3]=0x21; glyph[4]=0x5E; break;
    case 'R': glyph[0]=0x7F; glyph[1]=0x09; glyph[2]=0x19; glyph[3]=0x29; glyph[4]=0x46; break;
    case 'S': glyph[0]=0x46; glyph[1]=0x49; glyph[2]=0x49; glyph[3]=0x49; glyph[4]=0x31; break;
    case 'T': glyph[0]=0x01; glyph[1]=0x01; glyph[2]=0x7F; glyph[3]=0x01; glyph[4]=0x01; break;
    case 'U': glyph[0]=0x3F; glyph[1]=0x40; glyph[2]=0x40; glyph[3]=0x40; glyph[4]=0x3F; break;
    case 'V': glyph[0]=0x1F; glyph[1]=0x20; glyph[2]=0x40; glyph[3]=0x20; glyph[4]=0x1F; break;
    case 'W': glyph[0]=0x3F; glyph[1]=0x40; glyph[2]=0x38; glyph[3]=0x40; glyph[4]=0x3F; break;
    case 'X': glyph[0]=0x63; glyph[1]=0x14; glyph[2]=0x08; glyph[3]=0x14; glyph[4]=0x63; break;
    case 'Y': glyph[0]=0x07; glyph[1]=0x08; glyph[2]=0x70; glyph[3]=0x08; glyph[4]=0x07; break;
    case 'Z': glyph[0]=0x61; glyph[1]=0x51; glyph[2]=0x49; glyph[3]=0x45; glyph[4]=0x43; break;
    default: break;
  }
}

static void OLED_DrawChar(uint8_t x, uint8_t y, char c)
{
  uint8_t glyph[5];
  uint8_t col;
  uint8_t row;

  OLED_GetGlyph(c, glyph);

  for (col = 0U; col < 5U; col++)
  {
    for (row = 0U; row < 7U; row++)
    {
      if ((glyph[col] & (1U << row)) != 0U)
      {
        OLED_SetPixel((uint8_t)(x + col), (uint8_t)(y + row), 1U);
      }
    }
  }
}

static void OLED_DrawText(uint8_t x, uint8_t y, const char *s)
{
  while ((*s != '\0') && (x <= (OLED_WIDTH - 6U)))
  {
    OLED_DrawChar(x, y, *s);
    x = (uint8_t)(x + 6U);
    s++;
  }
}

static void OLED_DrawCharScale2(uint8_t x, uint8_t y, char c)
{
  uint8_t glyph[5];
  uint8_t col;
  uint8_t row;
  uint8_t sx;
  uint8_t sy;

  OLED_GetGlyph(c, glyph);

  for (col = 0U; col < 5U; col++)
  {
    for (row = 0U; row < 7U; row++)
    {
      if ((glyph[col] & (1U << row)) != 0U)
      {
        for (sx = 0U; sx < 2U; sx++)
        {
          for (sy = 0U; sy < 2U; sy++)
          {
            OLED_SetPixel((uint8_t)(x + col * 2U + sx), (uint8_t)(y + row * 2U + sy), 1U);
          }
        }
      }
    }
  }
}

static void OLED_DrawTextScale2(uint8_t x, uint8_t y, const char *s)
{
  while ((*s != '\0') && (x <= (OLED_WIDTH - 10U)))
  {
    OLED_DrawCharScale2(x, y, *s);
    x = (uint8_t)(x + 12U);
    s++;
  }
}

static void OLED_DrawUIntFixedScale2(uint8_t x, uint8_t y, uint32_t value, uint8_t width)
{
  char buf[11];
  uint8_t i;

  if (width > 10U)
  {
    width = 10U;
  }

  for (i = 0U; i < width; i++)
  {
    buf[width - 1U - i] = (char)('0' + (value % 10U));
    value /= 10U;
  }
  buf[width] = '\0';

  OLED_DrawTextScale2(x, y, buf);
}

static void OLED_DrawUIntFixed(uint8_t x, uint8_t y, uint32_t value, uint8_t width)
{
  char buf[11];
  uint8_t i;

  if (width > 10U)
  {
    width = 10U;
  }

  for (i = 0U; i < width; i++)
  {
    buf[width - 1U - i] = (char)('0' + (value % 10U));
    value /= 10U;
  }
  buf[width] = '\0';

  OLED_DrawText(x, y, buf);
}

static void OLED_DrawUInt(uint8_t x, uint8_t y, uint32_t value)
{
  char buf[11];
  char rev[11];
  uint8_t i = 0U;
  uint8_t j;

  if (value == 0U)
  {
    OLED_DrawChar(x, y, '0');
    return;
  }

  while ((value != 0U) && (i < 10U))
  {
    rev[i++] = (char)('0' + (value % 10U));
    value /= 10U;
  }

  for (j = 0U; j < i; j++)
  {
    buf[j] = rev[i - 1U - j];
  }
  buf[i] = '\0';

  OLED_DrawText(x, y, buf);
}

static const char *OLED_DirectionName(uint8_t dir)
{
  switch (dir)
  {
    case 1U: return "UP";
    case 2U: return "RIGHT";
    case 3U: return "DOWN";
    case 4U: return "LEFT";
    default: return "NONE";
  }
}

static const char *OLED_GameResultName(uint8_t result)
{
  switch (result)
  {
    case 1U: return "PERF";
    case 2U: return "GOOD";
    case 3U: return "MISS";
    case 4U: return "WRONG";
    default: return "----";
  }
}

static const char *OLED_ScaleName(int8_t level)
{
  if (level < 0)
  {
    return "LOW";
  }

  if (level > 0)
  {
    return "HIGH";
  }

  return "MID";
}

static const char *OLED_ScaleLetter(int8_t level)
{
  if (level < 0)
  {
    return "L";
  }

  if (level > 0)
  {
    return "H";
  }

  return "M";
}

static void OLED_DrawNoteName(uint8_t x, uint8_t y, uint8_t midi_note)
{
  uint8_t note_index;
  const char *name;

  if (midi_note == 0U)
  {
    OLED_DrawText(x, y, "--");
    return;
  }

  note_index = (uint8_t)(midi_note % 12U);

  /*
     Display solfege names instead of pitch names.
     Examples:
       60 -> DO
       62 -> RE
       64 -> MI
       65 -> FA
       67 -> SOL
       69 -> LA
       71 -> SI
       72 -> DO+
  */
  switch (note_index)
  {
    case 0U:
      name = (midi_note >= 72U) ? "DO+" : "DO";
      break;

    case 2U:
      name = (midi_note >= 74U) ? "RE+" : "RE";
      break;

    case 4U:
      name = (midi_note >= 76U) ? "MI+" : "MI";
      break;

    case 5U:
      name = (midi_note >= 77U) ? "FA+" : "FA";
      break;

    case 7U:
      name = (midi_note >= 79U) ? "SOL+" : "SOL";
      break;

    case 9U:
      name = (midi_note >= 81U) ? "LA+" : "LA";
      break;

    case 11U:
      name = (midi_note >= 83U) ? "SI+" : "SI";
      break;

    /* Your current project normally does not use semitone notes.
       Keep these readable just in case a later imported song contains them. */
    case 1U:
      name = "DO#";
      break;

    case 3U:
      name = "RE#";
      break;

    case 6U:
      name = "FA#";
      break;

    case 8U:
      name = "SOL#";
      break;

    case 10U:
      name = "LA#";
      break;

    default:
      name = "--";
      break;
  }

  OLED_DrawText(x, y, name);
}

static void OLED_DrawArrowSmall(int16_t x, int16_t y, uint8_t dir)
{
  int16_t i;

  /*
     Pixel icon format, not text.
     Direction codes:
       1 = UP, 2 = RIGHT, 3 = DOWN, 4 = LEFT.
     RIGHT must be visually tail-left/head-right.
     LEFT  must be visually head-left/tail-right.
  */

  /* The incoming x/y is the top-left corner of a 9x9 icon. */
  switch (dir)
  {
    case 1U: /* UP */
      for (i = 2; i <= 8; i++) OLED_SetPixelClipped(x + 4, y + i);
      OLED_SetPixelClipped(x + 4, y + 0);
      OLED_SetPixelClipped(x + 3, y + 1); OLED_SetPixelClipped(x + 5, y + 1);
      OLED_SetPixelClipped(x + 2, y + 2); OLED_SetPixelClipped(x + 6, y + 2);
      break;

    case 2U: /* RIGHT */
      for (i = 0; i <= 6; i++) OLED_SetPixelClipped(x + i, y + 4);
      OLED_SetPixelClipped(x + 8, y + 4);
      OLED_SetPixelClipped(x + 7, y + 3); OLED_SetPixelClipped(x + 7, y + 5);
      OLED_SetPixelClipped(x + 6, y + 2); OLED_SetPixelClipped(x + 6, y + 6);
      break;

    case 3U: /* DOWN */
      for (i = 0; i <= 6; i++) OLED_SetPixelClipped(x + 4, y + i);
      OLED_SetPixelClipped(x + 4, y + 8);
      OLED_SetPixelClipped(x + 3, y + 7); OLED_SetPixelClipped(x + 5, y + 7);
      OLED_SetPixelClipped(x + 2, y + 6); OLED_SetPixelClipped(x + 6, y + 6);
      break;

    case 4U: /* LEFT */
      for (i = 2; i <= 8; i++) OLED_SetPixelClipped(x + i, y + 4);
      OLED_SetPixelClipped(x + 0, y + 4);
      OLED_SetPixelClipped(x + 1, y + 3); OLED_SetPixelClipped(x + 1, y + 5);
      OLED_SetPixelClipped(x + 2, y + 2); OLED_SetPixelClipped(x + 2, y + 6);
      break;

    default:
      OLED_DrawText((uint8_t)x, (uint8_t)y, "-");
      break;
  }
}


static void OLED_DrawArrowLarge(int16_t x, int16_t y, uint8_t dir)
{
  int16_t i;

  /*
     Pixel icon format, not text.
     Direction codes:
       1 = UP, 2 = RIGHT, 3 = DOWN, 4 = LEFT.
     The previous large horizontal glyph had the arrowhead diagonals reversed.
  */

  /* 17x13 icon, x/y is the top-left corner. */
  switch (dir)
  {
    case 1U: /* UP */
      for (i = 3; i <= 12; i++)
      {
        OLED_SetPixelClipped(x + 8, y + i);
        OLED_SetPixelClipped(x + 9, y + i);
      }
      for (i = 0; i <= 4; i++)
      {
        OLED_SetPixelClipped(x + 8 - i, y + i);
        OLED_SetPixelClipped(x + 9 + i, y + i);
      }
      break;

    case 2U: /* RIGHT */
      for (i = 0; i <= 12; i++)
      {
        OLED_SetPixelClipped(x + i, y + 6);
        OLED_SetPixelClipped(x + i, y + 7);
      }
      /* Correct RIGHT arrowhead: diagonals converge to the right tip. */
      for (i = 0; i <= 4; i++)
      {
        OLED_SetPixelClipped(x + 12 + i, y + 2 + i);
        OLED_SetPixelClipped(x + 12 + i, y + 11 - i);
      }
      OLED_SetPixelClipped(x + 16, y + 6);
      OLED_SetPixelClipped(x + 16, y + 7);
      break;

    case 3U: /* DOWN */
      for (i = 0; i <= 9; i++)
      {
        OLED_SetPixelClipped(x + 8, y + i);
        OLED_SetPixelClipped(x + 9, y + i);
      }
      for (i = 0; i <= 4; i++)
      {
        OLED_SetPixelClipped(x + 4 + i, y + 8 + i);
        OLED_SetPixelClipped(x + 13 - i, y + 8 + i);
      }
      break;

    case 4U: /* LEFT */
      for (i = 4; i <= 16; i++)
      {
        OLED_SetPixelClipped(x + i, y + 6);
        OLED_SetPixelClipped(x + i, y + 7);
      }
      /* Correct LEFT arrowhead: diagonals converge to the left tip. */
      for (i = 0; i <= 4; i++)
      {
        OLED_SetPixelClipped(x + 4 - i, y + 2 + i);
        OLED_SetPixelClipped(x + 4 - i, y + 11 - i);
      }
      OLED_SetPixelClipped(x + 0, y + 6);
      OLED_SetPixelClipped(x + 0, y + 7);
      break;

    default:
      OLED_DrawText((uint8_t)x, (uint8_t)y, "--");
      break;
  }
}


static void OLED_DrawMusicArrowColumnOne(const uint8_t *queue, int16_t dy)
{
  uint8_t i;
  int16_t y;

  for (i = 0U; i < OLED_MUSIC_ARROW_QUEUE_LEN; i++)
  {
    y = (int16_t)OLED_MUSIC_ARROW_COL_Y + (int16_t)i * (int16_t)OLED_MUSIC_ARROW_ROW_H + dy;
    if ((y > ((int16_t)OLED_MUSIC_ARROW_COL_Y - 9)) &&
        (y < ((int16_t)OLED_MUSIC_ARROW_COL_Y + (int16_t)OLED_MUSIC_ARROW_COL_W + 32)))
    {
      OLED_DrawArrowSmall((int16_t)OLED_MUSIC_ARROW_ICON_X, y, queue[i]);
    }
  }
}


static void OLED_DrawMusicArrowColumn(void)
{
  int16_t travel;

  OLED_DrawVLine((uint8_t)(OLED_MUSIC_ARROW_COL_X - 3U), 10U, 53U);

  if (oled_music_arrow_anim_active != 0U)
  {
    travel = (int16_t)(((uint16_t)OLED_MUSIC_ARROW_ROW_H * (uint16_t)oled_music_arrow_anim_frame) /
                       (uint16_t)OLED_MUSIC_ARROW_FRAME_COUNT);
    OLED_DrawMusicArrowColumnOne(oled_music_arrow_old_queue, (int16_t)(-travel));
    OLED_DrawMusicArrowColumnOne(oled_music_arrow_queue, (int16_t)((int16_t)OLED_MUSIC_ARROW_ROW_H - travel));
  }
  else
  {
    OLED_DrawMusicArrowColumnOne(oled_music_arrow_queue, 0);
  }
}


/* ===================== UI drawing ===================== */

static void OLED_DrawDifficultyIcon(uint8_t x, uint8_t y, uint8_t difficulty)
{
  /* 23x9 gamepad + star difficulty badge.
     Level 1: one star lit.
     Level 2: two stars lit.
     This is more recognizable than the old tiny bar badge. */
  if (difficulty < 1U)
  {
    difficulty = 1U;
  }
  else if (difficulty > 2U)
  {
    difficulty = 2U;
  }

  /* Mini gamepad body. */
  OLED_DrawHLine((uint8_t)(x + 2U), (uint8_t)(y + 2U), 10U);
  OLED_DrawHLine((uint8_t)(x + 1U), (uint8_t)(y + 3U), 12U);
  OLED_DrawHLine((uint8_t)(x + 0U), (uint8_t)(y + 4U), 14U);
  OLED_DrawHLine((uint8_t)(x + 1U), (uint8_t)(y + 5U), 12U);
  OLED_DrawHLine((uint8_t)(x + 2U), (uint8_t)(y + 6U), 10U);

  /* D-pad and button dots. */
  OLED_SetPixel((uint8_t)(x + 4U), (uint8_t)(y + 4U), 1U);
  OLED_SetPixel((uint8_t)(x + 3U), (uint8_t)(y + 4U), 1U);
  OLED_SetPixel((uint8_t)(x + 5U), (uint8_t)(y + 4U), 1U);
  OLED_SetPixel((uint8_t)(x + 4U), (uint8_t)(y + 3U), 1U);
  OLED_SetPixel((uint8_t)(x + 4U), (uint8_t)(y + 5U), 1U);
  OLED_SetPixel((uint8_t)(x + 9U), (uint8_t)(y + 4U), 1U);
  OLED_SetPixel((uint8_t)(x + 11U), (uint8_t)(y + 4U), 1U);

  /* Star 1. */
  OLED_SetPixel((uint8_t)(x + 16U), (uint8_t)(y + 1U), 1U);
  OLED_SetPixel((uint8_t)(x + 15U), (uint8_t)(y + 2U), 1U);
  OLED_SetPixel((uint8_t)(x + 16U), (uint8_t)(y + 2U), 1U);
  OLED_SetPixel((uint8_t)(x + 17U), (uint8_t)(y + 2U), 1U);
  OLED_SetPixel((uint8_t)(x + 16U), (uint8_t)(y + 3U), 1U);

  if (difficulty >= 2U)
  {
    /* Star 2. */
    OLED_SetPixel((uint8_t)(x + 21U), (uint8_t)(y + 1U), 1U);
    OLED_SetPixel((uint8_t)(x + 20U), (uint8_t)(y + 2U), 1U);
    OLED_SetPixel((uint8_t)(x + 21U), (uint8_t)(y + 2U), 1U);
    OLED_SetPixel((uint8_t)(x + 22U), (uint8_t)(y + 2U), 1U);
    OLED_SetPixel((uint8_t)(x + 21U), (uint8_t)(y + 3U), 1U);
  }
  else
  {
    /* Empty second star outline point so the user can see there is a harder level. */
    OLED_SetPixel((uint8_t)(x + 21U), (uint8_t)(y + 2U), 1U);
  }
}

static void OLED_DrawMiniArrowNearCharacter(int16_t x, int16_t y, uint8_t dir)
{
  switch (dir)
  {
    case 1U: /* UP */
      OLED_DrawArrowSmall((int16_t)(x + 4), (int16_t)(y - 8), dir);
      break;

    case 2U: /* RIGHT */
      OLED_DrawArrowSmall((int16_t)(x + 16), (int16_t)(y + 6), dir);
      break;

    case 3U: /* DOWN */
      OLED_DrawArrowSmall((int16_t)(x + 4), (int16_t)(y + 18), dir);
      break;

    case 4U: /* LEFT */
      OLED_DrawArrowSmall((int16_t)(x - 8), (int16_t)(y + 6), dir);
      break;

    default:
      break;
  }
}

static void OLED_DrawGameCharacterFallen(int16_t x, int16_t y)
{
  /* Cute failed pose: the character lies down and waits until the next note
     resets result to NONE, then OLED_DrawGameCharacterPointer() stands it up. */
  OLED_DrawHLine((uint8_t)(x + 1), (uint8_t)(y + 17), 25U);   /* floor */

  /* Body lying flat. */
  OLED_DrawHLine((uint8_t)(x + 7), (uint8_t)(y + 12), 13U);
  OLED_DrawHLine((uint8_t)(x + 6), (uint8_t)(y + 13), 15U);
  OLED_DrawHLine((uint8_t)(x + 7), (uint8_t)(y + 14), 13U);

  /* Head. */
  OLED_DrawRect((uint8_t)(x + 1), (uint8_t)(y + 7), 7U, 7U);
  OLED_SetPixel((uint8_t)(x + 3), (uint8_t)(y + 9), 1U);
  OLED_SetPixel((uint8_t)(x + 5), (uint8_t)(y + 11), 1U);
  OLED_SetPixel((uint8_t)(x + 5), (uint8_t)(y + 9), 1U);
  OLED_SetPixel((uint8_t)(x + 3), (uint8_t)(y + 11), 1U);

  /* Dizzy marks. */
  OLED_SetPixel((uint8_t)(x + 20), (uint8_t)(y + 7), 1U);
  OLED_SetPixel((uint8_t)(x + 22), (uint8_t)(y + 6), 1U);
  OLED_SetPixel((uint8_t)(x + 24), (uint8_t)(y + 7), 1U);
  OLED_SetPixel((uint8_t)(x + 22), (uint8_t)(y + 8), 1U);
}

static void OLED_DrawGameCharacterPointer(int16_t x, int16_t y, uint8_t dir)
{
  uint8_t frame;
  int16_t bob;
  int16_t hx;
  int16_t hy;
  int16_t bx;
  int16_t by;

  frame = (uint8_t)(((HAL_GetTick() / 180U) + (uint32_t)oled_ui_game_note_index) & 0x01U);
  bob = (frame != 0U) ? 1 : 0;

  hx = x + 7;
  hy = y + bob;
  bx = x + 10;
  by = y + 9 + bob;

  /* Head: 8x8 rounded square face. */
  OLED_DrawHLine((uint8_t)(hx + 1), (uint8_t)(hy + 0), 6U);
  OLED_DrawHLine((uint8_t)(hx + 0), (uint8_t)(hy + 1), 8U);
  OLED_DrawHLine((uint8_t)(hx + 0), (uint8_t)(hy + 2), 8U);
  OLED_DrawHLine((uint8_t)(hx + 0), (uint8_t)(hy + 3), 8U);
  OLED_DrawHLine((uint8_t)(hx + 0), (uint8_t)(hy + 4), 8U);
  OLED_DrawHLine((uint8_t)(hx + 0), (uint8_t)(hy + 5), 8U);
  OLED_DrawHLine((uint8_t)(hx + 1), (uint8_t)(hy + 6), 6U);

  /* Face cuteness: eyes and smile. */
  OLED_SetPixel((uint8_t)(hx + 2), (uint8_t)(hy + 3), 0U);
  OLED_SetPixel((uint8_t)(hx + 5), (uint8_t)(hy + 3), 0U);
  OLED_SetPixel((uint8_t)(hx + 3), (uint8_t)(hy + 5), 0U);
  OLED_SetPixel((uint8_t)(hx + 4), (uint8_t)(hy + 5), 0U);

  /* Small body. */
  OLED_DrawRect((uint8_t)(bx - 2), (uint8_t)(by), 8U, 8U);
  OLED_DrawHLine((uint8_t)(bx - 1), (uint8_t)(by + 2), 6U);
  OLED_DrawHLine((uint8_t)(bx - 1), (uint8_t)(by + 3), 6U);

  /* Legs. */
  OLED_DrawVLine((uint8_t)(bx - 1), (uint8_t)(by + 8), 4U);
  OLED_DrawVLine((uint8_t)(bx + 4), (uint8_t)(by + 8), 4U);
  if (frame != 0U)
  {
    OLED_SetPixel((uint8_t)(bx - 2), (uint8_t)(by + 11), 1U);
    OLED_SetPixel((uint8_t)(bx + 5), (uint8_t)(by + 11), 1U);
  }

  /* Pointing arm changes with target direction. */
  switch (dir)
  {
    case 1U: /* UP */
      OLED_DrawVLine((uint8_t)(bx + 1), (uint8_t)(by - 6), 7U);
      OLED_SetPixel((uint8_t)(bx), (uint8_t)(by - 5), 1U);
      OLED_SetPixel((uint8_t)(bx + 2), (uint8_t)(by - 5), 1U);
      break;

    case 2U: /* RIGHT */
      OLED_DrawHLine((uint8_t)(bx + 5), (uint8_t)(by + 2), 8U);
      OLED_SetPixel((uint8_t)(bx + 13), (uint8_t)(by + 1), 1U);
      OLED_SetPixel((uint8_t)(bx + 13), (uint8_t)(by + 3), 1U);
      break;

    case 3U: /* DOWN */
      OLED_DrawVLine((uint8_t)(bx + 5), (uint8_t)(by + 6), 8U);
      OLED_SetPixel((uint8_t)(bx + 4), (uint8_t)(by + 13), 1U);
      OLED_SetPixel((uint8_t)(bx + 6), (uint8_t)(by + 13), 1U);
      break;

    case 4U: /* LEFT */
      OLED_DrawHLine((uint8_t)(bx - 10), (uint8_t)(by + 2), 8U);
      OLED_SetPixel((uint8_t)(bx - 11), (uint8_t)(by + 1), 1U);
      OLED_SetPixel((uint8_t)(bx - 11), (uint8_t)(by + 3), 1U);
      break;

    default:
      OLED_DrawHLine((uint8_t)(bx - 5), (uint8_t)(by + 2), 5U);
      OLED_DrawHLine((uint8_t)(bx + 6), (uint8_t)(by + 2), 5U);
      break;
  }

  OLED_DrawMiniArrowNearCharacter(x, y, dir);
}

static void OLED_DrawGameCharacter(int16_t x, int16_t y, uint8_t dir, uint8_t result)
{
  if ((result == 3U) || (result == 4U))
  {
    OLED_DrawGameCharacterFallen(x, (int16_t)(y + 3));
  }
  else
  {
    OLED_DrawGameCharacterPointer(x, y, dir);
  }
}

static void OLED_DrawHeader(const char *title)
{
  /* Pure text title only.
     Do not draw any filled banner or full-width separator line here; otherwise
     a white strip remains above/around titles such as MUSIC PLAY in all modes. */
  OLED_DrawText(2U, 0U, title);
}

static void OLED_DrawMode0(uint8_t current_note, uint8_t note_group, uint8_t direction)
{
  OLED_DrawHeader("MODE 0 NOTE");

  OLED_DrawText(2U, 10U, "PLAY");
  OLED_DrawText(58U, 10U, "SC:");
  OLED_DrawText(82U, 10U, OLED_ScaleName(oled_ui_scale_level));

  OLED_DrawText(2U, 24U, "NOTE:");
  OLED_DrawNoteName(38U, 24U, current_note);

  OLED_DrawText(78U, 24U, "MODE:");
  OLED_DrawUInt(112U, 24U, note_group);

  OLED_DrawText(2U, 44U, "DIR:");
  OLED_DrawText(32U, 44U, OLED_DirectionName(direction));
}

static void OLED_DrawMode1(uint8_t music_note, uint8_t music_index, uint8_t direction, uint8_t music_selected)
{
  (void)music_selected;

  OLED_DrawHeader("MUSIC PLAY");

  OLED_DrawText(2U, 10U, oled_music_title);

  OLED_DrawText(2U, 24U, "NEXT:");
  OLED_DrawNoteName(44U, 24U, music_note);

  OLED_DrawText(72U, 24U, "S:");
  OLED_DrawUIntFixed(84U, 24U, music_index, 2U);

  /* Bottom line: show current octave scale and recommended octave scale.
     The old DIR text / large arrow is intentionally removed.
     The right-side arrow queue is kept as the music gesture prompt animation. */
  OLED_DrawText(2U, 52U, "SC:");
  OLED_DrawText(26U, 52U, OLED_ScaleName(oled_ui_scale_level));
  OLED_DrawText(56U, 52U, "R:");
  OLED_DrawText(74U, 52U, OLED_ScaleName(oled_ui_recommended_scale_level));

  OLED_DrawMusicArrowColumn();
}

static void OLED_DrawMode2(uint32_t game_score)
{
  uint8_t source_x;
  uint8_t difficulty;

  /* Top line now shows the selected music name instead of a fixed page title. */
  OLED_DrawHeader(oled_music_title);

  difficulty = oled_ui_game_difficulty;
  if (difficulty < 1U)
  {
    difficulty = 1U;
  }
  else if (difficulty > 2U)
  {
    difficulty = 2U;
  }

  /* Score is moved down to make room for the song title.  The right side is
     reserved for a small dynamic mascot that points to the current direction. */
  OLED_DrawTextScale2(4U, 18U, "SCORE");
  OLED_DrawUIntFixedScale2(10U, 36U, game_score, 4U);

  OLED_DrawGameCharacter(94, 19, oled_ui_game_target_dir, oled_ui_game_result);

  /* Bottom compact HUD: clearer difficulty badge + source/song + combo/result. */
  OLED_DrawDifficultyIcon(0U, 54U, difficulty);

  source_x = 28U;
  if (oled_ui_game_source != 0U)
  {
    OLED_DrawText(source_x, 56U, "SD");
    OLED_DrawUIntFixed((uint8_t)(source_x + 14U), 56U, (uint32_t)(oled_ui_game_song_index + 1U), 2U);
  }
  else
  {
    OLED_DrawText(source_x, 56U, "ROM");
  }

  OLED_DrawText(62U, 56U, "C:");
  OLED_DrawUIntFixed(74U, 56U, oled_ui_game_combo, 2U);

  OLED_DrawText(93U, 56U, OLED_GameResultName(oled_ui_game_result));
}



static int16_t OLED_EaseProgress(uint16_t total, uint8_t i, uint8_t frame_count);
static void OLED_UI_AnimationTask(void);

static uint8_t OLED_BufferGetPixel(const uint8_t *buf, uint8_t x, uint8_t y)
{
  uint16_t index;
  uint8_t mask;

  if ((x >= OLED_WIDTH) || (y >= OLED_HEIGHT))
  {
    return 0U;
  }

  index = (uint16_t)x + ((uint16_t)(y >> 3U) * OLED_WIDTH);
  mask = (uint8_t)(1U << (y & 0x07U));

  return ((buf[index] & mask) != 0U) ? 1U : 0U;
}

static void OLED_BufferSetPixel(uint8_t *buf, int16_t x, int16_t y)
{
  uint16_t index;
  uint8_t mask;

  if ((x < 0) || (y < 0) || (x >= (int16_t)OLED_WIDTH) || (y >= (int16_t)OLED_HEIGHT))
  {
    return;
  }

  index = (uint16_t)x + ((uint16_t)(((uint16_t)y) >> 3U) * OLED_WIDTH);
  mask = (uint8_t)(1U << (((uint16_t)y) & 0x07U));
  buf[index] |= mask;
}


static void OLED_BufferClearPixel(uint8_t *buf, uint8_t x, uint8_t y)
{
  uint16_t index;
  uint8_t mask;

  if ((x >= OLED_WIDTH) || (y >= OLED_HEIGHT))
  {
    return;
  }

  index = (uint16_t)x + ((uint16_t)(y >> 3U) * OLED_WIDTH);
  mask = (uint8_t)(1U << (y & 0x07U));
  buf[index] &= (uint8_t)(~mask);
}

static void OLED_BufferClearRect(uint8_t *buf, uint8_t x, uint8_t y, uint8_t w, uint8_t h)
{
  uint8_t xx;
  uint8_t yy;

  for (yy = 0U; yy < h; yy++)
  {
    for (xx = 0U; xx < w; xx++)
    {
      OLED_BufferClearPixel(buf, (uint8_t)(x + xx), (uint8_t)(y + yy));
    }
  }
}

static void OLED_CopyRegionShifted(const uint8_t *src,
                                   uint8_t region_x,
                                   uint8_t region_y,
                                   uint8_t region_w,
                                   uint8_t region_h,
                                   int16_t dx,
                                   int16_t dy)
{
  uint8_t x;
  uint8_t y;
  int16_t dst_x;
  int16_t dst_y;
  int16_t region_right;
  int16_t region_bottom;

  region_right = (int16_t)region_x + (int16_t)region_w;
  region_bottom = (int16_t)region_y + (int16_t)region_h;

  for (y = 0U; y < region_h; y++)
  {
    for (x = 0U; x < region_w; x++)
    {
      if (OLED_BufferGetPixel(src, (uint8_t)(region_x + x), (uint8_t)(region_y + y)) != 0U)
      {
        dst_x = (int16_t)region_x + (int16_t)x + dx;
        dst_y = (int16_t)region_y + (int16_t)y + dy;

        /* Clip the moving digit inside its own small window. This prevents
           the digit from sliding through the fixed "MODE:" label. */
        if ((dst_x >= (int16_t)region_x) &&
            (dst_x < region_right) &&
            (dst_y >= (int16_t)region_y) &&
            (dst_y < region_bottom))
        {
          OLED_BufferSetPixel(oled_buffer, dst_x, dst_y);
        }
      }
    }
  }
}

static void OLED_PlayMode0GroupDigitSlide(uint8_t gesture)
{
  uint8_t i;
  uint8_t ok;
  uint8_t frame_count;
  int16_t travel;
  int16_t old_dx;
  int16_t new_dx;

  frame_count = OLED_SLIDE_FRAME_COUNT;

  for (i = 0U; i <= frame_count; i++)
  {
    travel = OLED_EaseProgress(OLED_MODE0_GROUP_DIGIT_W, i, frame_count);

    if (gesture == 3U)
    {
      /* LEFT: old digit exits left, new digit enters from right. */
      old_dx = (int16_t)(-travel);
      new_dx = (int16_t)((int16_t)OLED_MODE0_GROUP_DIGIT_W - travel);
    }
    else
    {
      /* RIGHT: old digit exits right, new digit enters from left. */
      old_dx = travel;
      new_dx = (int16_t)(travel - (int16_t)OLED_MODE0_GROUP_DIGIT_W);
    }

    memcpy(oled_buffer, oled_slide_old_buffer, OLED_BUFFER_SIZE);
    OLED_BufferClearRect(oled_buffer,
                         OLED_MODE0_GROUP_DIGIT_X,
                         OLED_MODE0_GROUP_DIGIT_Y,
                         OLED_MODE0_GROUP_DIGIT_W,
                         OLED_MODE0_GROUP_DIGIT_H);

    OLED_CopyRegionShifted(oled_slide_old_buffer,
                           OLED_MODE0_GROUP_DIGIT_X,
                           OLED_MODE0_GROUP_DIGIT_Y,
                           OLED_MODE0_GROUP_DIGIT_W,
                           OLED_MODE0_GROUP_DIGIT_H,
                           old_dx,
                           0);

    OLED_CopyRegionShifted(oled_slide_new_buffer,
                           OLED_MODE0_GROUP_DIGIT_X,
                           OLED_MODE0_GROUP_DIGIT_Y,
                           OLED_MODE0_GROUP_DIGIT_W,
                           OLED_MODE0_GROUP_DIGIT_H,
                           new_dx,
                           0);

    ok = OLED_UpdateScreen();
    oled_ui_status = (ok != 0U) ? 0U : 6U;
    oled_ui_refresh_count++;

    if (OLED_SLIDE_FRAME_DELAY_MS != 0U)
    {
      HAL_Delay(OLED_SLIDE_FRAME_DELAY_MS);
    }
  }

  oled_ui_group_local_slide_count++;
  oled_ui_group_local_slide_last_gesture = gesture;
}

static void OLED_RenderPageSnapshot(uint8_t *dst,
                                    uint8_t app_mode,
                                    uint8_t current_note,
                                    uint8_t note_group,
                                    uint8_t direction,
                                    uint8_t music_note,
                                    uint8_t music_index,
                                    uint8_t music_selected,
                                    uint32_t game_score)
{
  OLED_ClearBuffer();

  if (app_mode == OLED_UI_MODE_MUSIC)
  {
    OLED_DrawMode1(music_note, music_index, direction, music_selected);
  }
  else if (app_mode == OLED_UI_MODE_GAME)
  {
    OLED_DrawMode2(game_score);
  }
  else
  {
    OLED_DrawMode0(current_note, note_group, direction);
  }

  memcpy(dst, oled_buffer, OLED_BUFFER_SIZE);
}

static void OLED_ComposeSlideFrame(const uint8_t *old_buf,
                                   const uint8_t *new_buf,
                                   int16_t old_dx,
                                   int16_t old_dy,
                                   int16_t new_dx,
                                   int16_t new_dy)
{
  uint8_t x;
  uint8_t y;

  OLED_ClearBuffer();

  for (y = 0U; y < OLED_HEIGHT; y++)
  {
    for (x = 0U; x < OLED_WIDTH; x++)
    {
      if (OLED_BufferGetPixel(old_buf, x, y) != 0U)
      {
        OLED_BufferSetPixel(oled_buffer, (int16_t)x + old_dx, (int16_t)y + old_dy);
      }

      if (OLED_BufferGetPixel(new_buf, x, y) != 0U)
      {
        OLED_BufferSetPixel(oled_buffer, (int16_t)x + new_dx, (int16_t)y + new_dy);
      }
    }
  }
}


static int16_t OLED_EaseProgress(uint16_t total, uint8_t i, uint8_t frame_count)
{
  /* Smoothstep easing: 3t^2 - 2t^3, scaled by 1000. */
  uint32_t t;
  uint32_t tt;
  uint32_t e;

  if (frame_count == 0U)
  {
    return (int16_t)total;
  }

  if (i >= frame_count)
  {
    return (int16_t)total;
  }

  t = ((uint32_t)i * 1000UL) / (uint32_t)frame_count;
  tt = (t * t) / 1000UL;
  e = ((3UL * tt) - ((2UL * tt * t) / 1000UL));

  return (int16_t)(((uint32_t)total * e) / 1000UL);
}

static void OLED_PlaySlideAnimation(uint8_t gesture)
{
  uint8_t i;
  uint8_t ok;
  uint8_t frame_count;
  int16_t travel;
  int16_t p;
  int16_t old_dx;
  int16_t old_dy;
  int16_t new_dx;
  int16_t new_dy;

  /* More frames + faster software I2C. This feels more like continuous
     page sliding while keeping the blocking time acceptable. */
  frame_count = OLED_SLIDE_FRAME_COUNT;

  for (i = 0U; i <= frame_count; i++)
  {
    old_dx = 0;
    old_dy = 0;
    new_dx = 0;
    new_dy = 0;

    if ((gesture == 3U) || (gesture == 4U))
    {
      /* PAJ left/right: horizontal page slide. */
      travel = OLED_EaseProgress(OLED_WIDTH, i, frame_count);

      if (gesture == 3U)
      {
        /* LEFT: old page exits to left, new page enters from right. */
        old_dx = (int16_t)(-travel);
        new_dx = (int16_t)((int16_t)OLED_WIDTH - travel);
      }
      else
      {
        /* RIGHT: old page exits to right, new page enters from left. */
        old_dx = travel;
        new_dx = (int16_t)(travel - (int16_t)OLED_WIDTH);
      }
    }
    else
    {
      /* PAJ up/down: vertical page slide for big-mode switching. */
      p = OLED_EaseProgress(OLED_HEIGHT, i, frame_count);

      if (gesture == 1U)
      {
        /* UP: old page exits upward, new page enters from bottom. */
        old_dy = (int16_t)(-p);
        new_dy = (int16_t)((int16_t)OLED_HEIGHT - p);
      }
      else
      {
        /* DOWN: old page exits downward, new page enters from top. */
        old_dy = p;
        new_dy = (int16_t)(p - (int16_t)OLED_HEIGHT);
      }
    }

    OLED_ComposeSlideFrame(oled_slide_old_buffer,
                           oled_slide_new_buffer,
                           old_dx,
                           old_dy,
                           new_dx,
                           new_dy);

    ok = OLED_UpdateScreen();
    oled_ui_status = (ok != 0U) ? 0U : 5U;
    oled_ui_refresh_count++;

    if (OLED_SLIDE_FRAME_DELAY_MS != 0U)
    {
      HAL_Delay(OLED_SLIDE_FRAME_DELAY_MS);
    }
  }
}


static void OLED_DrawMode0GroupDigitSlideFrame(uint8_t i)
{
  uint8_t ok;
  int16_t travel;
  int16_t old_dx;
  int16_t new_dx;

  travel = OLED_EaseProgress(OLED_MODE0_GROUP_DIGIT_W, i, oled_anim_frame_count);

  if (oled_anim_gesture == 3U)
  {
    /* LEFT: old digit exits left, new digit enters from right. */
    old_dx = (int16_t)(-travel);
    new_dx = (int16_t)((int16_t)OLED_MODE0_GROUP_DIGIT_W - travel);
  }
  else
  {
    /* RIGHT: old digit exits right, new digit enters from left. */
    old_dx = travel;
    new_dx = (int16_t)(travel - (int16_t)OLED_MODE0_GROUP_DIGIT_W);
  }

  memcpy(oled_buffer, oled_slide_old_buffer, OLED_BUFFER_SIZE);
  OLED_BufferClearRect(oled_buffer,
                       OLED_MODE0_GROUP_DIGIT_X,
                       OLED_MODE0_GROUP_DIGIT_Y,
                       OLED_MODE0_GROUP_DIGIT_W,
                       OLED_MODE0_GROUP_DIGIT_H);

  OLED_CopyRegionShifted(oled_slide_old_buffer,
                         OLED_MODE0_GROUP_DIGIT_X,
                         OLED_MODE0_GROUP_DIGIT_Y,
                         OLED_MODE0_GROUP_DIGIT_W,
                         OLED_MODE0_GROUP_DIGIT_H,
                         old_dx,
                         0);

  OLED_CopyRegionShifted(oled_slide_new_buffer,
                         OLED_MODE0_GROUP_DIGIT_X,
                         OLED_MODE0_GROUP_DIGIT_Y,
                         OLED_MODE0_GROUP_DIGIT_W,
                         OLED_MODE0_GROUP_DIGIT_H,
                         new_dx,
                         0);

#if (OLED_GROUP_DIGIT_PARTIAL_UPDATE_ENABLE != 0U)
  {
    uint8_t ux;
    uint8_t uy;
    uint8_t uw;
    uint8_t uh;

    ux = (OLED_MODE0_GROUP_DIGIT_X > OLED_GROUP_DIGIT_UPDATE_PAD_X) ?
         (uint8_t)(OLED_MODE0_GROUP_DIGIT_X - OLED_GROUP_DIGIT_UPDATE_PAD_X) : 0U;
    uy = (OLED_MODE0_GROUP_DIGIT_Y > OLED_GROUP_DIGIT_UPDATE_PAD_Y) ?
         (uint8_t)(OLED_MODE0_GROUP_DIGIT_Y - OLED_GROUP_DIGIT_UPDATE_PAD_Y) : 0U;
    uw = (uint8_t)(OLED_MODE0_GROUP_DIGIT_W + (OLED_GROUP_DIGIT_UPDATE_PAD_X * 2U));
    uh = (uint8_t)(OLED_MODE0_GROUP_DIGIT_H + (OLED_GROUP_DIGIT_UPDATE_PAD_Y * 2U));

    ok = OLED_UpdateArea(ux, uy, uw, uh);
    oled_ui_partial_refresh_count++;
  }
#else
  ok = OLED_UpdateScreen();
#endif

  oled_ui_status = (ok != 0U) ? 0U : 6U;
  oled_ui_refresh_count++;
}

static void OLED_DrawPageSlideFrame(uint8_t i)
{
  uint8_t ok;
  int16_t travel;
  int16_t p;
  int16_t old_dx;
  int16_t old_dy;
  int16_t new_dx;
  int16_t new_dy;

  old_dx = 0;
  old_dy = 0;
  new_dx = 0;
  new_dy = 0;

  if ((oled_anim_gesture == 3U) || (oled_anim_gesture == 4U))
  {
    travel = OLED_EaseProgress(OLED_WIDTH, i, oled_anim_frame_count);

    if (oled_anim_gesture == 3U)
    {
      old_dx = (int16_t)(-travel);
      new_dx = (int16_t)((int16_t)OLED_WIDTH - travel);
    }
    else
    {
      old_dx = travel;
      new_dx = (int16_t)(travel - (int16_t)OLED_WIDTH);
    }
  }
  else
  {
    p = OLED_EaseProgress(OLED_HEIGHT, i, oled_anim_frame_count);

    if (oled_anim_gesture == 1U)
    {
      old_dy = (int16_t)(-p);
      new_dy = (int16_t)((int16_t)OLED_HEIGHT - p);
    }
    else
    {
      old_dy = p;
      new_dy = (int16_t)(p - (int16_t)OLED_HEIGHT);
    }
  }

  OLED_ComposeSlideFrame(oled_slide_old_buffer,
                         oled_slide_new_buffer,
                         old_dx,
                         old_dy,
                         new_dx,
                         new_dy);

  ok = OLED_UpdateScreen();
  oled_ui_status = (ok != 0U) ? 0U : 5U;
  oled_ui_refresh_count++;
}

static void OLED_FinishSlideAnimation(void)
{
  memcpy(oled_buffer, oled_slide_new_buffer, OLED_BUFFER_SIZE);

  oled_last_mode = oled_anim_final_mode;
  oled_last_note = oled_anim_final_note;
  oled_last_note_group = oled_anim_final_group;
  oled_last_dir = oled_anim_final_dir;
  oled_last_music_note = oled_anim_final_music_note;
  oled_last_music_index = oled_anim_final_music_index;
  oled_last_music_selected = oled_anim_final_music_selected;
  oled_last_score = oled_anim_final_score;
  oled_last_scale_level = oled_ui_scale_level;
  oled_last_recommended_scale_level = oled_ui_recommended_scale_level;
  oled_ui_last_refresh_tick = HAL_GetTick();

  if (oled_anim_type == OLED_SLIDE_TYPE_GROUP_DIGIT)
  {
    oled_ui_group_local_slide_count++;
    oled_ui_group_local_slide_last_gesture = oled_anim_gesture;
  }

  oled_anim_active = 0U;
  oled_anim_type = OLED_SLIDE_TYPE_NONE;
  oled_ui_slide_active = 0U;
  oled_ui_slide_type = OLED_SLIDE_TYPE_NONE;
  oled_ui_slide_finish_count++;
}

static void OLED_StartSlideAnimation(uint8_t type,
                                     uint8_t gesture,
                                     uint8_t final_mode,
                                     uint8_t final_note,
                                     uint8_t final_group,
                                     uint8_t final_dir,
                                     uint8_t final_music_note,
                                     uint8_t final_music_index,
                                     uint8_t final_music_selected,
                                     uint32_t final_score)
{
  oled_anim_active = 1U;
  oled_anim_type = type;
  oled_anim_gesture = gesture;
  oled_anim_frame = 0U;
  oled_anim_frame_count = OLED_SLIDE_FRAME_COUNT;
  oled_anim_next_tick = 0U;

  oled_anim_final_mode = final_mode;
  oled_anim_final_note = final_note;
  oled_anim_final_group = final_group;
  oled_anim_final_dir = final_dir;
  oled_anim_final_music_note = final_music_note;
  oled_anim_final_music_index = final_music_index;
  oled_anim_final_music_selected = final_music_selected;
  oled_anim_final_score = final_score;

  oled_ui_slide_active = 1U;
  oled_ui_slide_type = type;
  oled_ui_slide_frame = 0U;
  oled_ui_slide_gesture = gesture;
  oled_ui_slide_start_count++;
}

static void OLED_UI_AnimationTask(void)
{
  uint32_t now_tick;

  if (oled_anim_active == 0U)
  {
    return;
  }

  now_tick = HAL_GetTick();
  if ((oled_anim_frame != 0U) && (now_tick < oled_anim_next_tick))
  {
    return;
  }

  if (oled_anim_type == OLED_SLIDE_TYPE_GROUP_DIGIT)
  {
    OLED_DrawMode0GroupDigitSlideFrame(oled_anim_frame);
  }
  else
  {
    OLED_DrawPageSlideFrame(oled_anim_frame);
  }

  oled_ui_slide_frame = oled_anim_frame;

  if (oled_anim_frame >= oled_anim_frame_count)
  {
    OLED_FinishSlideAnimation();
    return;
  }

  oled_anim_frame++;
  oled_anim_next_tick = now_tick + OLED_SLIDE_FRAME_INTERVAL_MS;
}

static void OLED_DrawBootScreen(void)
{
  OLED_ClearBuffer();
  OLED_DrawRect(0U, 0U, 128U, 64U);
  OLED_DrawText(16U, 16U, "GESTURE MUSIC");
  OLED_DrawText(20U, 30U, "OLED READY");
  OLED_DrawText(16U, 44U, "SW I2C PD11/12");
  (void)OLED_UpdateScreen();
}

/* ===================== Public functions ===================== */

void OLED_UI_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  uint8_t ok;

  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();

  /* PD6 as OLED pseudo-GND. */
  HAL_GPIO_WritePin(OLED_GND_GPIO_Port, OLED_GND_Pin, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin = OLED_GND_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(OLED_GND_GPIO_Port, &GPIO_InitStruct);
  HAL_GPIO_WritePin(OLED_GND_GPIO_Port, OLED_GND_Pin, GPIO_PIN_RESET);

  /* PG12 as OLED pseudo-VCC. */
  HAL_GPIO_WritePin(OLED_VCC_GPIO_Port, OLED_VCC_Pin, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin = OLED_VCC_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(OLED_VCC_GPIO_Port, &GPIO_InitStruct);
  HAL_GPIO_WritePin(OLED_VCC_GPIO_Port, OLED_VCC_Pin, GPIO_PIN_SET);

  /* PD11/PD12 as software-I2C open-drain. */
  HAL_GPIO_WritePin(OLED_SCL_GPIO_Port, OLED_SCL_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(OLED_SDA_GPIO_Port, OLED_SDA_Pin, GPIO_PIN_SET);
  GPIO_InitStruct.Pin = OLED_SCL_Pin | OLED_SDA_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);
  HAL_GPIO_WritePin(OLED_SCL_GPIO_Port, OLED_SCL_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(OLED_SDA_GPIO_Port, OLED_SDA_Pin, GPIO_PIN_SET);

  HAL_Delay(80U);

  ok = OLED_TestAddress();
  oled_ui_present = ok;

  if (ok == 0U)
  {
    oled_ui_status = 1U;
    return;
  }

  /* SSD1306 128x64 init sequence. */
  ok &= OLED_WriteCommand(0xAEU); /* Display OFF */
  ok &= OLED_WriteCommand(0x20U); ok &= OLED_WriteCommand(0x00U); /* Horizontal addressing */
  ok &= OLED_WriteCommand(0xB0U);
  ok &= OLED_WriteCommand(0xC8U); /* COM scan dec */
  ok &= OLED_WriteCommand(0x00U);
  ok &= OLED_WriteCommand(0x10U);
  ok &= OLED_WriteCommand(0x40U);
  ok &= OLED_WriteCommand(0x81U); ok &= OLED_WriteCommand(0x7FU); /* Contrast */
  ok &= OLED_WriteCommand(0xA1U); /* Segment remap */
  ok &= OLED_WriteCommand(0xA6U); /* Normal display */
  ok &= OLED_WriteCommand(0xA8U); ok &= OLED_WriteCommand(0x3FU); /* Multiplex */
  ok &= OLED_WriteCommand(0xA4U);
  ok &= OLED_WriteCommand(0xD3U); ok &= OLED_WriteCommand(0x00U); /* Offset */
  ok &= OLED_WriteCommand(0xD5U); ok &= OLED_WriteCommand(0x80U); /* Clock */
  ok &= OLED_WriteCommand(0xD9U); ok &= OLED_WriteCommand(0xF1U); /* Precharge */
  ok &= OLED_WriteCommand(0xDAU); ok &= OLED_WriteCommand(0x12U); /* COM pins */
  ok &= OLED_WriteCommand(0xDBU); ok &= OLED_WriteCommand(0x40U); /* VCOMH */
  ok &= OLED_WriteCommand(0x8DU); ok &= OLED_WriteCommand(0x14U); /* Charge pump */
  ok &= OLED_WriteCommand(0xAFU); /* Display ON */

  oled_ui_status = (ok != 0U) ? 0U : 2U;

  OLED_DrawBootScreen();
  oled_ui_last_refresh_tick = HAL_GetTick();
}

void OLED_UI_Task(uint8_t app_mode,
                  uint8_t current_note,
                  uint8_t note_group,
                  uint8_t direction,
                  uint8_t music_note,
                  uint8_t music_index,
                  uint8_t music_selected,
                  uint32_t game_score)
{
  uint32_t now_tick;
  uint8_t changed;
  uint8_t ok;

  if (oled_ui_present == 0U)
  {
    return;
  }

  if (oled_anim_active != 0U)
  {
    OLED_UI_AnimationTask();
    return;
  }

  now_tick = HAL_GetTick();

  changed = 0U;
  if (app_mode != oled_last_mode) changed = 1U;
  if (current_note != oled_last_note) changed = 1U;
  if (note_group != oled_last_note_group) changed = 1U;
  if (direction != oled_last_dir) changed = 1U;
  if (music_note != oled_last_music_note) changed = 1U;
  if (music_index != oled_last_music_index) changed = 1U;
  if (music_selected != oled_last_music_selected) changed = 1U;
  if (game_score != oled_last_score) changed = 1U;
  if (app_mode == OLED_UI_MODE_GAME)
  {
    if (oled_ui_game_difficulty != oled_last_game_difficulty) changed = 1U;
    if (oled_ui_game_source != oled_last_game_source) changed = 1U;
    if (oled_ui_game_song_index != oled_last_game_song_index) changed = 1U;
    if (oled_ui_game_target_dir != oled_last_game_target_dir) changed = 1U;
    if (oled_ui_game_target_note != oled_last_game_target_note) changed = 1U;
    if (oled_ui_game_note_index != oled_last_game_note_index) changed = 1U;
    if (oled_ui_game_result != oled_last_game_result) changed = 1U;
    if (oled_ui_game_combo != oled_last_game_combo) changed = 1U;
  }
  if (app_mode != OLED_UI_MODE_GAME)
  {
    if (oled_ui_scale_level != oled_last_scale_level) changed = 1U;
    if (oled_ui_recommended_scale_level != oled_last_recommended_scale_level) changed = 1U;
  }
  if ((app_mode == OLED_UI_MODE_MUSIC) && (oled_music_arrow_anim_active != 0U)) changed = 1U;

  if ((changed == 0U) && ((now_tick - oled_ui_last_refresh_tick) < 1000U))
  {
    return;
  }

  if ((app_mode == OLED_UI_MODE_MUSIC) && (oled_music_arrow_anim_active != 0U))
  {
    if ((now_tick - oled_ui_last_refresh_tick) < OLED_MUSIC_ARROW_FRAME_INTERVAL_MS)
    {
      return;
    }
  }
  else if ((now_tick - oled_ui_last_refresh_tick) < OLED_UI_REFRESH_MS)
  {
    return;
  }

  oled_last_mode = app_mode;
  oled_last_note = current_note;
  oled_last_note_group = note_group;
  oled_last_dir = direction;
  oled_last_music_note = music_note;
  oled_last_music_index = music_index;
  oled_last_music_selected = music_selected;
  oled_last_score = game_score;
  oled_last_game_difficulty = oled_ui_game_difficulty;
  oled_last_game_source = oled_ui_game_source;
  oled_last_game_song_index = oled_ui_game_song_index;
  oled_last_game_target_dir = oled_ui_game_target_dir;
  oled_last_game_target_note = oled_ui_game_target_note;
  oled_last_game_note_index = oled_ui_game_note_index;
  oled_last_game_result = oled_ui_game_result;
  oled_last_game_combo = oled_ui_game_combo;
  oled_last_scale_level = oled_ui_scale_level;
  oled_last_recommended_scale_level = oled_ui_recommended_scale_level;
  oled_ui_last_refresh_tick = now_tick;

  OLED_ClearBuffer();

  if (app_mode == OLED_UI_MODE_MUSIC)
  {
    OLED_DrawMode1(music_note, music_index, direction, music_selected);
  }
  else if (app_mode == OLED_UI_MODE_GAME)
  {
    OLED_DrawMode2(game_score);
  }
  else
  {
    OLED_DrawMode0(current_note, note_group, direction);
  }

  ok = OLED_UpdateScreen();
  oled_ui_status = (ok != 0U) ? 0U : 3U;
  oled_ui_refresh_count++;

  if ((app_mode == OLED_UI_MODE_MUSIC) && (oled_music_arrow_anim_active != 0U))
  {
    if (oled_music_arrow_anim_frame < OLED_MUSIC_ARROW_FRAME_COUNT)
    {
      oled_music_arrow_anim_frame++;
    }
    else
    {
      oled_music_arrow_anim_active = 0U;
      oled_ui_music_arrow_active = 0U;
      oled_ui_music_arrow_slide_count++;
    }
  }
}


void OLED_UI_SetScaleInfo(int8_t current_level, int8_t recommended_level)
{
  if (current_level < -1)
  {
    current_level = -1;
  }
  else if (current_level > 1)
  {
    current_level = 1;
  }

  if (recommended_level < -1)
  {
    recommended_level = -1;
  }
  else if (recommended_level > 1)
  {
    recommended_level = 1;
  }

  if ((oled_ui_scale_level == current_level) &&
      (oled_ui_recommended_scale_level == recommended_level))
  {
    return;
  }

  oled_ui_scale_level = current_level;
  oled_ui_recommended_scale_level = recommended_level;
  oled_ui_scale_update_count++;

  /* Force the next normal OLED task to repaint mode 0 / mode 1.
     Do not start or cancel any slide animation here. */
  oled_last_scale_level = 127;
}

void OLED_UI_SetMusicTitle(uint8_t is_sd, const char *name)
{
  uint8_t i;
  uint8_t j = 0U;

  if (is_sd != 0U)
  {
    oled_music_title[j++] = 'S';
    oled_music_title[j++] = 'D';
    oled_music_title[j++] = ':';
  }
  else
  {
    oled_music_title[j++] = 'R';
    oled_music_title[j++] = 'O';
    oled_music_title[j++] = 'M';
    oled_music_title[j++] = ':';
  }

  if ((name == NULL) || (name[0] == '\0'))
  {
    name = (is_sd != 0U) ? "SONG" : "DANGO";
  }

  for (i = 0U; (j < (OLED_MUSIC_TITLE_SIZE - 1U)) && (name[i] != '\0'); i++)
  {
    char c = name[i];

    if ((c >= 'a') && (c <= 'z'))
    {
      c = (char)(c - 'a' + 'A');
    }

    if (((c >= 'A') && (c <= 'Z')) ||
        ((c >= '0') && (c <= '9')) ||
        (c == '-') || (c == ':') || (c == ' '))
    {
      oled_music_title[j++] = c;
    }
  }

  oled_music_title[j] = '\0';
  oled_last_music_selected = 0xFFU;
}

void OLED_UI_SetMusicArrowQueue(uint8_t dir0,
                                uint8_t dir1,
                                uint8_t dir2,
                                uint8_t dir3)
{
  uint8_t next_queue[OLED_MUSIC_ARROW_QUEUE_LEN];
  uint8_t i;
  uint8_t changed;

  next_queue[0] = dir0;
  next_queue[1] = dir1;
  next_queue[2] = dir2;
  next_queue[3] = dir3;

  changed = 0U;
  for (i = 0U; i < OLED_MUSIC_ARROW_QUEUE_LEN; i++)
  {
    if (oled_music_arrow_queue[i] != next_queue[i])
    {
      changed = 1U;
      break;
    }
  }

  if (changed == 0U)
  {
    return;
  }

  memcpy(oled_music_arrow_old_queue, oled_music_arrow_queue, OLED_MUSIC_ARROW_QUEUE_LEN);
  memcpy(oled_music_arrow_queue, next_queue, OLED_MUSIC_ARROW_QUEUE_LEN);

  oled_music_arrow_anim_active = 1U;
  oled_music_arrow_anim_frame = 0U;
  oled_music_arrow_next_tick = HAL_GetTick();
  oled_ui_music_arrow_active = 1U;
  oled_ui_music_arrow_update_count++;

  /* Force the next OLED_UI_Task() to repaint the mode-1 page. */
  oled_last_music_index = 0xFFU;
}


void OLED_UI_SetGameInfo(uint32_t score,
                         uint8_t difficulty,
                         uint8_t source,
                         uint8_t song_index,
                         uint8_t target_dir,
                         uint8_t target_note,
                         uint16_t note_index,
                         uint8_t result,
                         uint8_t combo)
{
  (void)score;

  if (difficulty < 1U)
  {
    difficulty = 1U;
  }
  else if (difficulty > 2U)
  {
    difficulty = 2U;
  }

  if (source != 0U)
  {
    source = 1U;
  }

  oled_ui_game_difficulty = difficulty;
  oled_ui_game_source = source;
  oled_ui_game_song_index = song_index;
  oled_ui_game_target_dir = target_dir;
  oled_ui_game_target_note = target_note;
  oled_ui_game_note_index = note_index;
  oled_ui_game_result = result;
  oled_ui_game_combo = combo;
  oled_ui_game_info_update_count++;

  /* Force game page repaint when only compact game state changes. */
  oled_last_game_result = 0xFFU;
}


void OLED_UI_ShowPAJSlide(uint8_t gesture,
                          uint8_t old_mode,
                          uint8_t new_mode,
                          uint8_t note_group,
                          uint8_t music_selected)
{
  uint8_t old_note;
  uint8_t old_group;
  uint8_t old_dir;
  uint8_t old_music_note;
  uint8_t old_music_index;
  uint8_t old_music_selected;
  uint32_t old_score;

  if (oled_ui_present == 0U)
  {
    return;
  }

  /* This function no longer draws an extra "PAJ SLIDE" page. It takes the
     currently cached normal page as the old page, renders the updated normal
     page as the new page, then slides between the two pages. */

  old_note = (oled_last_note == 0xFFU) ? 0U : oled_last_note;
  old_group = (oled_last_note_group == 0xFFU) ? note_group : oled_last_note_group;
  old_dir = (oled_last_dir == 0xFFU) ? 0U : oled_last_dir;
  old_music_note = (oled_last_music_note == 0xFFU) ? 0U : oled_last_music_note;
  old_music_index = (oled_last_music_index == 0xFFU) ? 0U : oled_last_music_index;
  old_music_selected = (oled_last_music_selected == 0xFFU) ? music_selected : oled_last_music_selected;
  old_score = (oled_last_score == 0xFFFFFFFFUL) ? 0UL : oled_last_score;

  OLED_RenderPageSnapshot(oled_slide_old_buffer,
                          old_mode,
                          old_note,
                          old_group,
                          old_dir,
                          old_music_note,
                          old_music_index,
                          old_music_selected,
                          old_score);

  OLED_RenderPageSnapshot(oled_slide_new_buffer,
                          new_mode,
                          old_note,
                          note_group,
                          old_dir,
                          old_music_note,
                          old_music_index,
                          music_selected,
                          old_score);

  if ((old_mode == OLED_UI_MODE_NOTE) &&
      (new_mode == OLED_UI_MODE_NOTE) &&
      ((gesture == 3U) || (gesture == 4U)))
  {
    OLED_StartSlideAnimation(OLED_SLIDE_TYPE_GROUP_DIGIT,
                             gesture,
                             new_mode,
                             old_note,
                             note_group,
                             old_dir,
                             old_music_note,
                             old_music_index,
                             music_selected,
                             old_score);
  }
  else
  {
    OLED_StartSlideAnimation(OLED_SLIDE_TYPE_PAGE,
                             gesture,
                             new_mode,
                             old_note,
                             note_group,
                             old_dir,
                             old_music_note,
                             old_music_index,
                             music_selected,
                             old_score);
  }
}