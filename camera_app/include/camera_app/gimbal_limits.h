#ifndef CAMERA_APP_GIMBAL_LIMITS_H
#define CAMERA_APP_GIMBAL_LIMITS_H

#include "apcam/target.h"
#include <stdbool.h>

/* The gimbal's pitch range on its mounting, in degrees, for everything that
 * drives it or reports it. A target can mirror it for an inverted camera:
 * the Z2-Mini goes 110 degrees down and 100 up upright, 100 down and 110 up
 * inverted. */
static inline void ca_gimbal_pitch_range(bool inverted, float *minimum, float *maximum)
{
    *minimum = inverted ? APCAM_GIMBAL_PITCH_MIN_INVERTED : APCAM_GIMBAL_PITCH_MIN;
    *maximum = inverted ? APCAM_GIMBAL_PITCH_MAX_INVERTED : APCAM_GIMBAL_PITCH_MAX;
}

#endif
