#include "ai_gesture_model.h"

void ai_gesture_init_features(GestureFeatures* features,
    int32_t dx, int32_t dy, int32_t abs_dx, int32_t abs_dy,
    int32_t major, int32_t minor, int32_t path, int32_t duration,
    int32_t speed, int32_t confidence, int32_t straightness,
    int32_t x_start, int32_t y_start, int32_t z_start,
    int32_t x_end, int32_t y_end, int32_t z_end,
    int32_t samples, int32_t motion_steps, int32_t drop_count) {
    features->dx = dx;
    features->dy = dy;
    features->abs_dx = abs_dx;
    features->abs_dy = abs_dy;
    features->major = major;
    features->minor = minor;
    features->path = path;
    features->duration = duration;
    features->speed = speed;
    features->confidence = confidence;
    features->straightness = straightness;
    features->x_start = x_start;
    features->y_start = y_start;
    features->z_start = z_start;
    features->x_end = x_end;
    features->y_end = y_end;
    features->z_end = z_end;
    features->samples = samples;
    features->motion_steps = motion_steps;
    features->drop_count = drop_count;

    features->values[0] = (float)features->dx;
    features->values[1] = (float)features->dy;
    features->values[2] = (float)features->abs_dx;
    features->values[3] = (float)features->abs_dy;
    features->values[4] = (float)features->major;
    features->values[5] = (float)features->minor;
    features->values[6] = (float)features->path;
    features->values[7] = (float)features->duration;
    features->values[8] = (float)features->speed;
    features->values[9] = (float)features->confidence;
    features->values[10] = (float)features->straightness;
    features->values[11] = (float)features->x_start;
    features->values[12] = (float)features->y_start;
    features->values[13] = (float)features->z_start;
    features->values[14] = (float)features->x_end;
    features->values[15] = (float)features->y_end;
    features->values[16] = (float)features->z_end;
    features->values[17] = (float)features->samples;
    features->values[18] = (float)features->motion_steps;
    features->values[19] = (float)features->drop_count;
}