#include "paj7620.h"
#include <stddef.h>

/* ========= User parameters ========= */
#define PAJ_I2C_HANDLE               hi2c3
#define PAJ_I2C_TIMEOUT_MS           8U
#define PAJ_TASK_PERIOD_MS           25U
#define PAJ_EVENT_COOLDOWN_MS        140U

/* ========= PAJ7620 registers ========= */
#define PAJ_REG_BANK_SEL             0xEFU
#define PAJ_REG_PART_ID_L            0x00U
#define PAJ_REG_PART_ID_H            0x01U
#define PAJ_REG_GES_RESULT_0         0x43U
#define PAJ_REG_GES_RESULT_1         0x44U

#define PAJ_PART_ID_L_EXPECT         0x20U
#define PAJ_PART_ID_H_EXPECT         0x76U

/* Gesture flags in bank0 reg 0x43 and 0x44 */
#define PAJ_FLAG_UP                  0x01U
#define PAJ_FLAG_DOWN                0x02U
#define PAJ_FLAG_LEFT                0x04U
#define PAJ_FLAG_RIGHT               0x08U
#define PAJ_FLAG_FORWARD             0x10U
#define PAJ_FLAG_BACKWARD            0x20U
#define PAJ_FLAG_CLOCKWISE           0x40U
#define PAJ_FLAG_ANTICLOCKWISE       0x80U
#define PAJ_FLAG_WAVE                0x01U

/* ========= Watch variables ========= */
volatile uint8_t  paj_ready = 0U;
volatile uint8_t  paj_init_status = PAJ7620_ERR_NOT_READY;
volatile uint8_t  paj_last_gesture = PAJ_GESTURE_NONE;
volatile uint8_t  paj_raw_gesture0 = 0U;
volatile uint8_t  paj_raw_gesture1 = 0U;
volatile uint8_t  paj_id_l = 0U;
volatile uint8_t  paj_id_h = 0U;
volatile uint8_t  paj_read_status = 0U;
volatile uint32_t paj_event_seq = 0U;
volatile uint32_t paj_detect_count = 0U;
volatile uint32_t paj_i2c_error_count = 0U;
volatile uint32_t paj_poll_count = 0U;
volatile uint32_t paj_last_event_tick = 0U;

/*
 * Minimal PAJ7620U2 init table, based on public Seeed Grove Gesture PAJ7620U2
 * register configuration. It puts the sensor into gesture mode.
 */
static const uint8_t paj_init_reg_array[][2] =
{
    /* BANK 0 */
    {0xEF, 0x00},
    {0x37, 0x07},
    {0x38, 0x17},
    {0x39, 0x06},
    {0x42, 0x01},
    {0x46, 0x2D},
    {0x47, 0x0F},
    {0x48, 0x3C},
    {0x49, 0x00},
    {0x4A, 0x1E},
    {0x4C, 0x20},
    {0x51, 0x10},
    {0x5E, 0x10},
    {0x60, 0x27},
    {0x80, 0x42},
    {0x81, 0x44},
    {0x82, 0x04},
    {0x8B, 0x01},
    {0x90, 0x06},
    {0x95, 0x0A},
    {0x96, 0x0C},
    {0x97, 0x05},
    {0x9A, 0x14},
    {0x9C, 0x3F},
    {0xA5, 0x19},
    {0xCC, 0x19},
    {0xCD, 0x0B},
    {0xCE, 0x13},
    {0xCF, 0x64},
    {0xD0, 0x21},

    /* BANK 1 */
    {0xEF, 0x01},
    {0x02, 0x0F},
    {0x03, 0x10},
    {0x04, 0x02},
    {0x25, 0x01},
    {0x27, 0x39},
    {0x28, 0x7F},
    {0x29, 0x08},
    {0x3E, 0xFF},
    {0x5E, 0x3D},
    {0x65, 0x96},
    {0x67, 0x97},
    {0x69, 0xCD},
    {0x6A, 0x01},
    {0x6D, 0x2C},
    {0x6E, 0x01},
    {0x72, 0x01},
    {0x73, 0x35},
    {0x77, 0x01},

    /* Back to BANK 0 */
    {0xEF, 0x00}
};

static uint8_t PAJ_WriteReg(uint8_t reg, uint8_t val)
{
    HAL_StatusTypeDef st;

    st = HAL_I2C_Mem_Write(&PAJ_I2C_HANDLE,
                           PAJ7620_I2C_ADDR_8BIT,
                           reg,
                           I2C_MEMADD_SIZE_8BIT,
                           &val,
                           1U,
                           PAJ_I2C_TIMEOUT_MS);

    if (st != HAL_OK)
    {
        paj_i2c_error_count++;
        return PAJ7620_ERR_I2C;
    }

    return PAJ7620_OK;
}

static uint8_t PAJ_ReadReg(uint8_t reg, uint8_t *val)
{
    HAL_StatusTypeDef st;

    if (val == NULL)
    {
        return PAJ7620_ERR_I2C;
    }

    st = HAL_I2C_Mem_Read(&PAJ_I2C_HANDLE,
                          PAJ7620_I2C_ADDR_8BIT,
                          reg,
                          I2C_MEMADD_SIZE_8BIT,
                          val,
                          1U,
                          PAJ_I2C_TIMEOUT_MS);

    if (st != HAL_OK)
    {
        paj_i2c_error_count++;
        return PAJ7620_ERR_I2C;
    }

    return PAJ7620_OK;
}

static uint8_t PAJ_SelectBank(uint8_t bank)
{
    return PAJ_WriteReg(PAJ_REG_BANK_SEL, bank ? 1U : 0U);
}

static uint8_t PAJ_DecodeGesture(uint8_t data0, uint8_t data1)
{
    if ((data1 & PAJ_FLAG_WAVE) != 0U)
    {
        return PAJ_GESTURE_WAVE;
    }

    /*
       Physical PAJ direction remap for the current mounting orientation.

       Original physical PAJ directions are remapped as follows:
         UP    -> LEFT
         DOWN  -> RIGHT
         LEFT  -> DOWN
         RIGHT -> UP

       This keeps the rest of the application logic unchanged. main.c still
       receives PAJ_GESTURE_UP / DOWN / LEFT / RIGHT, but those values are now
       already corrected for the actual module orientation.
    */
    /* Rotation gestures are used as octave-scale commands. Read them before
       cardinal directions because PAJ may report a rotation together with a
       transient direction bit during the circular movement. */
    if ((data0 & PAJ_FLAG_CLOCKWISE) != 0U)     return PAJ_GESTURE_CLOCKWISE;
    if ((data0 & PAJ_FLAG_ANTICLOCKWISE) != 0U) return PAJ_GESTURE_ANTICLOCKWISE;

    if ((data0 & PAJ_FLAG_UP) != 0U)            return PAJ_GESTURE_LEFT;
    if ((data0 & PAJ_FLAG_DOWN) != 0U)          return PAJ_GESTURE_RIGHT;
    if ((data0 & PAJ_FLAG_LEFT) != 0U)          return PAJ_GESTURE_DOWN;
    if ((data0 & PAJ_FLAG_RIGHT) != 0U)         return PAJ_GESTURE_UP;
    if ((data0 & PAJ_FLAG_FORWARD) != 0U)       return PAJ_GESTURE_FORWARD;
    if ((data0 & PAJ_FLAG_BACKWARD) != 0U)      return PAJ_GESTURE_BACKWARD;

    return PAJ_GESTURE_NONE;
}

uint8_t PAJ7620_Init(void)
{
    uint8_t ret;
    uint32_t i;

    paj_ready = 0U;
    paj_init_status = PAJ7620_ERR_NOT_READY;
    paj_last_gesture = PAJ_GESTURE_NONE;
    paj_raw_gesture0 = 0U;
    paj_raw_gesture1 = 0U;
    paj_read_status = 0U;
    paj_event_seq = 0U;
    paj_detect_count = 0U;
    paj_poll_count = 0U;

    HAL_Delay(80U); /* PAJ module power-on stabilization */

    /* Probe I2C device first. */
    if (HAL_I2C_IsDeviceReady(&PAJ_I2C_HANDLE, PAJ7620_I2C_ADDR_8BIT, 3U, 50U) != HAL_OK)
    {
        paj_i2c_error_count++;
        paj_init_status = PAJ7620_ERR_I2C;
        return paj_init_status;
    }

    ret = PAJ_SelectBank(0U);
    if (ret != PAJ7620_OK)
    {
        paj_init_status = ret;
        return ret;
    }

    ret = PAJ_ReadReg(PAJ_REG_PART_ID_L, (uint8_t *)&paj_id_l);
    if (ret != PAJ7620_OK)
    {
        paj_init_status = ret;
        return ret;
    }

    ret = PAJ_ReadReg(PAJ_REG_PART_ID_H, (uint8_t *)&paj_id_h);
    if (ret != PAJ7620_OK)
    {
        paj_init_status = ret;
        return ret;
    }

    /* Some clone modules may not return ID correctly before full init.
       Treat wrong ID as error but still visible in Watch. */
    if ((paj_id_l != PAJ_PART_ID_L_EXPECT) || (paj_id_h != PAJ_PART_ID_H_EXPECT))
    {
        paj_init_status = PAJ7620_ERR_ID;
        return paj_init_status;
    }

    for (i = 0U; i < (uint32_t)(sizeof(paj_init_reg_array) / sizeof(paj_init_reg_array[0])); i++)
    {
        ret = PAJ_WriteReg(paj_init_reg_array[i][0], paj_init_reg_array[i][1]);
        if (ret != PAJ7620_OK)
        {
            paj_init_status = ret;
            return ret;
        }
        HAL_Delay(1U);
    }

    (void)PAJ_SelectBank(0U);

    paj_ready = 1U;
    paj_init_status = PAJ7620_OK;
    return PAJ7620_OK;
}

void PAJ7620_Task(void)
{
    static uint32_t last_poll_tick = 0U;
    uint32_t now;
    uint8_t data0 = 0U;
    uint8_t data1 = 0U;
    uint8_t gesture;
    uint8_t ret;

    if (paj_ready == 0U)
    {
        return;
    }

    now = HAL_GetTick();
    if ((now - last_poll_tick) < PAJ_TASK_PERIOD_MS)
    {
        return;
    }
    last_poll_tick = now;
    paj_poll_count++;

    ret = PAJ_SelectBank(0U);
    if (ret != PAJ7620_OK)
    {
        paj_read_status = ret;
        return;
    }

    ret = PAJ_ReadReg(PAJ_REG_GES_RESULT_0, &data0);
    if (ret != PAJ7620_OK)
    {
        paj_read_status = ret;
        return;
    }

    ret = PAJ_ReadReg(PAJ_REG_GES_RESULT_1, &data1);
    if (ret != PAJ7620_OK)
    {
        paj_read_status = ret;
        return;
    }

    paj_read_status = PAJ7620_OK;
    paj_raw_gesture0 = data0;
    paj_raw_gesture1 = data1;

    gesture = PAJ_DecodeGesture(data0, data1);

    if (gesture != PAJ_GESTURE_NONE)
    {
        paj_detect_count++;

        if ((now - paj_last_event_tick) >= PAJ_EVENT_COOLDOWN_MS)
        {
            paj_last_gesture = gesture;
            paj_event_seq++;
            paj_last_event_tick = now;
        }
    }
}

const char *PAJ7620_GestureName(uint8_t gesture)
{
    switch (gesture)
    {
        case PAJ_GESTURE_UP:            return "UP";
        case PAJ_GESTURE_DOWN:          return "DOWN";
        case PAJ_GESTURE_LEFT:          return "LEFT";
        case PAJ_GESTURE_RIGHT:         return "RIGHT";
        case PAJ_GESTURE_FORWARD:       return "FORWARD";
        case PAJ_GESTURE_BACKWARD:      return "BACKWARD";
        case PAJ_GESTURE_CLOCKWISE:     return "CLOCKWISE";
        case PAJ_GESTURE_ANTICLOCKWISE: return "ANTICLOCKWISE";
        case PAJ_GESTURE_WAVE:          return "WAVE";
        default:                        return "NONE";
    }
}