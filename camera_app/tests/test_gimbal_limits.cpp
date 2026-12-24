/* The gimbal's pitch range on its mounting, as tracking stops at it and
 * GIMBAL_DEVICE_INFORMATION reports it: built for the Z2-Mini, 110 degrees
 * down and 100 up upright, 100 down and 110 up inverted; built for a target
 * that does not mirror it, the same range either way. */
#include "camera_app/gimbal_limits.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

int main(void)
{
    float minimum, maximum;
    ca_gimbal_pitch_range(false, &minimum, &maximum);
    const float upright[2] = {minimum, maximum};
    ca_gimbal_pitch_range(true, &minimum, &maximum);
#if APCAM_TARGET == APCAM_TARGET_Z2_MINI
    assert(upright[0] == -110.0f && upright[1] == 100.0f);
    assert(minimum == -100.0f && maximum == 110.0f);
    puts("PASS Z2-Mini pitch range: upright -110 to 100, inverted -100 to 110, for tracking and MAVLink");
#else
    assert(minimum == upright[0] && maximum == upright[1]);
    puts("PASS pitch range: the same upright and inverted");
#endif
    return 0;
}
