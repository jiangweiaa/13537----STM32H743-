#ifndef __PAJ7620_H
#define __PAJ7620_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "i2c.h"
#include <stdint.h>

/*
 * PAJ7620U2 gesture sensor driver for STM32 HAL, I2C3 version.
 * Default 7-bit I2C address: 0x73. STM32 HAL uses left-shifted 8-bit address internally.
 */

#define PAJ7620_I2C_ADDR_7BIT        0x73U
#define PAJ7620_I2C_ADDR_8BIT        (PAJ7620_I2C_ADDR_7BIT << 1)

#define PAJ7620_OK                   0U
#define PAJ7620_ERR_I2C              1U
#define PAJ7620_ERR_ID               2U
#define PAJ7620_ERR_NOT_READY        3U

typedef enum
{
    PAJ_GESTURE_NONE = 0,
    PAJ_GESTURE_UP,
    PAJ_GESTURE_DOWN,
    PAJ_GESTURE_LEFT,
    PAJ_GESTURE_RIGHT,
    PAJ_GESTURE_FORWARD,
    PAJ_GESTURE_BACKWARD,
    PAJ_GESTURE_CLOCKWISE,
    PAJ_GESTURE_ANTICLOCKWISE,
    PAJ_GESTURE_WAVE
} PAJ_Gesture_t;

extern volatile uint8_t  paj_ready;
extern volatile uint8_t  paj_init_status;
extern volatile uint8_t  paj_last_gesture;
extern volatile uint8_t  paj_raw_gesture0;
extern volatile uint8_t  paj_raw_gesture1;
extern volatile uint8_t  paj_id_l;
extern volatile uint8_t  paj_id_h;
extern volatile uint8_t  paj_read_status;
extern volatile uint32_t paj_event_seq;
extern volatile uint32_t paj_detect_count;
extern volatile uint32_t paj_i2c_error_count;
extern volatile uint32_t paj_poll_count;
extern volatile uint32_t paj_last_event_tick;

uint8_t PAJ7620_Init(void);
void    PAJ7620_Task(void);
const char *PAJ7620_GestureName(uint8_t gesture);

#ifdef __cplusplus
}
#endif

#endif /* __PAJ7620_H */