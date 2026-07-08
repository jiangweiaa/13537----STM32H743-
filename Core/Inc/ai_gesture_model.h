#ifndef AI_GESTURE_MODEL_H
#define AI_GESTURE_MODEL_H

#include <stdint.h>
#include <stdbool.h>

/* Direction definitions */
#define GESTURE_NONE    0
#define GESTURE_UP      1
#define GESTURE_RIGHT   2
#define GESTURE_DOWN    3
#define GESTURE_LEFT    4

/* Number of features used for classification */
#define GESTURE_NUM_FEATURES 20

/* Feature indices */
#define GESTURE_FEAT_DX 0
#define GESTURE_FEAT_DY 1
#define GESTURE_FEAT_ABS_DX 2
#define GESTURE_FEAT_ABS_DY 3
#define GESTURE_FEAT_MAJOR 4
#define GESTURE_FEAT_MINOR 5
#define GESTURE_FEAT_PATH 6
#define GESTURE_FEAT_DURATION 7
#define GESTURE_FEAT_SPEED 8
#define GESTURE_FEAT_CONFIDENCE 9
#define GESTURE_FEAT_STRAIGHTNESS 10
#define GESTURE_FEAT_X_START 11
#define GESTURE_FEAT_Y_START 12
#define GESTURE_FEAT_Z_START 13
#define GESTURE_FEAT_X_END 14
#define GESTURE_FEAT_Y_END 15
#define GESTURE_FEAT_Z_END 16
#define GESTURE_FEAT_SAMPLES 17
#define GESTURE_FEAT_MOTION_STEPS 18
#define GESTURE_FEAT_DROP_COUNT 19

/* Gesture features structure */
typedef struct {
    int32_t dx;
    int32_t dy;
    int32_t abs_dx;
    int32_t abs_dy;
    int32_t major;
    int32_t minor;
    int32_t path;
    int32_t duration;
    int32_t speed;
    int32_t confidence;
    int32_t straightness;
    int32_t x_start;
    int32_t y_start;
    int32_t z_start;
    int32_t x_end;
    int32_t y_end;
    int32_t z_end;
    int32_t samples;
    int32_t motion_steps;
    int32_t drop_count;
    float values[GESTURE_NUM_FEATURES];
} GestureFeatures;

/*
 * @brief Initialize GestureFeatures from raw values
 * @param features: Pointer to GestureFeatures struct
 * @param dx: X direction displacement
 * @param dy: Y direction displacement
 * @param abs_dx: Absolute value of dx
 * @param abs_dy: Absolute value of dy
 * @param major: Major direction displacement
 * @param minor: Minor direction displacement
 * @param path: Total path length
 * @param duration: Gesture duration in ms
 * @param speed: Speed feature
 * @param confidence: Confidence value
 * @param straightness: Path straightness
 * @param x_start: Start X coordinate
 * @param y_start: Start Y coordinate
 * @param z_start: Start Z coordinate
 * @param x_end: End X coordinate
 * @param y_end: End Y coordinate
 * @param z_end: End Z coordinate
 * @param samples: Number of valid samples
 * @param motion_steps: Number of motion steps
 * @param drop_count: Number of dropped segments
 */
void ai_gesture_init_features(GestureFeatures* features,
    int32_t dx, int32_t dy, int32_t abs_dx, int32_t abs_dy,
    int32_t major, int32_t minor, int32_t path, int32_t duration,
    int32_t speed, int32_t confidence, int32_t straightness,
    int32_t x_start, int32_t y_start, int32_t z_start,
    int32_t x_end, int32_t y_end, int32_t z_end,
    int32_t samples, int32_t motion_steps, int32_t drop_count);

/*
 * @brief Classify gesture direction
 * @param features: Pointer to GestureFeatures struct
 * @return Direction code: 0=NONE, 1=UP, 2=RIGHT, 3=DOWN, 4=LEFT
 */
int ai_gesture_classify(const GestureFeatures* features);

/*
 * @brief Classify gesture direction with confidence
 * @param features: Pointer to GestureFeatures struct
 * @param confidence: Output pointer for confidence value (0.0-1.0)
 * @return Direction code: 0=NONE, 1=UP, 2=RIGHT, 3=DOWN, 4=LEFT
 */
int ai_gesture_classify_with_confidence(const GestureFeatures* features, float* confidence);

#endif /* AI_GESTURE_MODEL_H */