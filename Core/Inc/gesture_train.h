#ifndef __GESTURE_TRAIN_H
#define __GESTURE_TRAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

/*
 * Gesture training CSV output module.
 *
 * Hardware:
 *   USART1_TX -> CH340 RXD
 *   GND       -> CH340 GND
 *
 * Current CubeMX mapping:
 *   PB14 = USART1_TX
 *   PB15 = USART1_RX
 *
 * Serial assistant:
 *   115200, 8 data bits, no parity, 1 stop bit
 *
 * Version:
 *   preprocessed_collector_v3
 *
 * Collection policy:
 *   - Use the existing MGC3130 preprocessing result in mgc3130.c:
 *       mgc_ctrl_x / mgc_ctrl_y / mgc_ctrl_z / mgc_ctrl_fresh / mgc_input_active
 *   - Do NOT depend on old stroke recognition success.
 *   - Do NOT use mgc_stroke_event_seq as trigger.
 *   - Use a relaxed segmentation only for collecting training data.
 *   - One complete hand enter -> slide -> quiet/leave segment outputs one CSV line.
 *   - Stop automatically after GESTURE_TRAIN_TARGET_COUNT samples.
 */

#define GESTURE_TRAIN_ENABLE                 1U
#define GESTURE_TRAIN_PRINT_HEADER           1U
#define GESTURE_TRAIN_BOOT_TEST_ENABLE       1U

#define GESTURE_TRAIN_LABEL_NONE             0U
#define GESTURE_TRAIN_LABEL_LEFT             1U
#define GESTURE_TRAIN_LABEL_RIGHT            2U
#define GESTURE_TRAIN_LABEL_UP               3U
#define GESTURE_TRAIN_LABEL_DOWN             4U

/*
 * Change this macro before collecting each class.
 * Collect one class at a time, then merge CSV files on PC.
 */
#define GESTURE_TRAIN_LABEL                  GESTURE_TRAIN_LABEL_LEFT

/* Stop printing new data after this many samples for current label. */
#define GESTURE_TRAIN_TARGET_COUNT           100U

/* Keep the same axis compensation as the current recognizer. */
#define GESTURE_TRAIN_X_SCALE_Q10            1024U
#define GESTURE_TRAIN_Y_SCALE_Q10            1850U

/* Buffer size: MGC period is about 5 ms. 180 points is enough for about 900 ms. */
#define GESTURE_TRAIN_BUFFER_SIZE            180U

/* Use existing preprocessed coordinates, so these thresholds can be relaxed. */
#define GESTURE_TRAIN_ENTER_SETTLE_MS        70U
#define GESTURE_TRAIN_MIN_SAMPLE_COUNT       4U
#define GESTURE_TRAIN_MIN_DURATION_MS        30U
#define GESTURE_TRAIN_MIN_MAJOR_DIRECTION    2600U
#define GESTURE_TRAIN_MIN_MAJOR_NONE         0U
#define GESTURE_TRAIN_STEP_MOTION_TH         300U
#define GESTURE_TRAIN_QUIET_END_MS           120U
#define GESTURE_TRAIN_MAX_CAPTURE_MS         1200U

/* Start/end feature windows, using preprocessed coordinate averages. */
#define GESTURE_TRAIN_AVG_WINDOW             3U

/* Optional sanity rejection for already-preprocessed coordinates.
 * Default 0: trust mgc3130.c preprocessing.
 * Set 1 only if you still see x/y near 0 or 65535 in CSV.
 */
#define GESTURE_TRAIN_USE_SANITY_REJECT      0U
#define GESTURE_TRAIN_AXIS_MIN_VALID         300U
#define GESTURE_TRAIN_AXIS_MAX_VALID         65200U
#define GESTURE_TRAIN_Z_MIN_VALID            2000U
#define GESTURE_TRAIN_Z_MAX_VALID            63000U

#define GESTURE_TRAIN_WAIT_RELEASE_AFTER_OUT 1U

void GestureTrain_Init(void);
void GestureTrain_Task(void);
void GestureTrain_PrintHeader(void);
void GestureTrain_PrintText(const char *text);

#ifdef __cplusplus
}
#endif

#endif /* __GESTURE_TRAIN_H */