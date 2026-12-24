#ifndef CAMERA_APP_GIMBAL_SETPOINT_H
#define CAMERA_APP_GIMBAL_SETPOINT_H

#include <math.h>
#include <stdbool.h>

/* What a gimbal can reach, in radians: its pitch and yaw ranges, and a yaw
 * taken off a setpoint's yaw before it is checked against them (the
 * vehicle's, for a yaw in the earth frame; else 0). */
struct ca_gimbal_reach {
    double pitch_min, pitch_max, yaw_min, yaw_max, yaw_offset;
};

/* The pitch and yaw, in radians, that a gimbal setpoint's quaternion
 * (w, x, y, z) asks for, as GIMBAL_DEVICE_SET_ATTITUDE carries it; NAN for a
 * quaternion that names no attitude (all zero, or not finite).
 *
 * ArduPilot sends a gimbal without a roll axis setpoints without roll: a yaw,
 * then a pitch. Those read exactly, also past straight down or up, for a
 * gimbal that goes there: the yaw is 2 atan2(z, w), the pitch twice the
 * other half angle. Read as Euler angles, a pitch past vertical becomes the
 * pitch short of it, half a turn away in yaw, so -110 at yaw 0 would read as
 * -70 at yaw 180, and a one-degree step across straight down as a turn of
 * the gimbal. q and -q read alike, also at a yaw of exactly half a turn.
 *
 * A setpoint with roll (more than CA_GIMBAL_SETPOINT_ROLL) reads as where it
 * points the camera. Two pairs of pitch and yaw point it there: the pitch
 * within 90 degrees, and the pitch past vertical at the yaw half a turn away.
 * It reads as the pair the gimbal can reach (reach, to within
 * CA_GIMBAL_SETPOINT_MARGIN); when it can reach both or neither, or reach is
 * NULL, as the pair whose roll is nearer the setpoint's. -110 at yaw 0 with
 * a degree of roll is then -110 at yaw 0, as without roll, and not -70 at
 * yaw 180, where a gimbal that turns less than half a turn stops at its yaw
 * limit.
 *
 * The roll is the setpoint's own, its Euler angle: the turn about the axis
 * the camera points along, which near vertical is as large as far from it.
 * A setpoint past vertical without roll has half a turn of it, read so, and
 * counts as without. One with up to CA_GIMBAL_SETPOINT_ROLL of roll reads as
 * one without: to 110 degrees of pitch, within a quarter of a degree of
 * where it points, further nearer half a turn. Within
 * CA_GIMBAL_SETPOINT_VERTICAL of straight down or up, roll and yaw turn the
 * camera alike and cannot be told apart: there a setpoint reads as one
 * without roll. */
#define CA_GIMBAL_SETPOINT_ROLL 0.0087266463  /* radians: 0.5 degree */
#define CA_GIMBAL_SETPOINT_VERTICAL 1.0e-4    /* the pitch's cosine: 0.006 degree from vertical */
#define CA_GIMBAL_SETPOINT_MARGIN 1.7453292519943295e-4  /* radians: 0.01 degree */

/* Whether a setpoint's quaternion names an attitude: finite, not all zero. */
static inline bool ca_gimbal_setpoint_valid(const float q[4])
{
    const double w = q[0], x = q[1], y = q[2], z = q[3];
    const double norm = sqrt(w * w + x * x + y * y + z * z);
    return norm > 1e-6 && isfinite(norm);
}

/* An angle in radians, in (-pi, pi]. */
static inline double ca_gimbal_setpoint_wrap(double angle)
{
    const double half_turn = 3.14159265358979323846;
    angle = remainder(angle, 2.0 * half_turn);
    return angle <= -half_turn ? angle + 2.0 * half_turn : angle;
}

/* Whether the gimbal reaches a pitch and yaw. */
static inline bool ca_gimbal_setpoint_reaches(const struct ca_gimbal_reach *reach, double pitch, double yaw)
{
    const double margin = CA_GIMBAL_SETPOINT_MARGIN, turn = 2.0 * 3.14159265358979323846;
    if (!(pitch >= reach->pitch_min - margin && pitch <= reach->pitch_max + margin)) return false;
    /* A yaw range need not lie within half a turn of 0. */
    const double gimbal_yaw = ca_gimbal_setpoint_wrap(yaw - reach->yaw_offset);
    for (int turns = -1; turns <= 1; turns++) {
        const double candidate = gimbal_yaw + turns * turn;
        if (candidate >= reach->yaw_min - margin && candidate <= reach->yaw_max + margin) return true;
    }
    return false;
}

static inline void ca_gimbal_setpoint_angles(const float q[4], const struct ca_gimbal_reach *reach, float *pitch,
                                             float *yaw)
{
    const double half_turn = 3.14159265358979323846;
    if (!ca_gimbal_setpoint_valid(q)) {
        *pitch = *yaw = NAN;
        return;
    }
    double w = q[0], x = q[1], y = q[2], z = q[3];
    const double norm = sqrt(w * w + x * x + y * y + z * z);
    w /= norm; x /= norm; y /= norm; z /= norm;
    /* q and -q are the same attitude: take the one with w > 0, so the half
     * yaw lies within 90 degrees. With w zero, a yaw of exactly half a turn,
     * the one with z > 0 (then y, then x), so that both read +180 degrees;
     * -0 counts as 0. */
    if (w < 0.0 || (w == 0.0 && (z < 0.0 || (z == 0.0 && (y < 0.0 || (y == 0.0 && x < 0.0)))))) {
        w = -w; x = -x; y = -y; z = -z;
    }
    w += 0.0; x += 0.0; y += 0.0; z += 0.0;
    /* Where the camera's axis points (r11, r21, r31), and how high its pitch
     * axis and its up axis reach (r32, r33). The pitch's cosine scales both
     * pairs, so their angles are the yaw and the roll whatever the pitch. */
    const double r11 = 1.0 - 2.0 * (y * y + z * z), r21 = 2.0 * (x * y + w * z), r31 = 2.0 * (x * z - w * y);
    const double r32 = 2.0 * (y * z + w * x), r33 = 1.0 - 2.0 * (x * x + y * y);
    const double cos_pitch = hypot(r11, r21), roll = fabs(atan2(r32, r33));
    if (cos_pitch < CA_GIMBAL_SETPOINT_VERTICAL || fmin(roll, half_turn - roll) <= CA_GIMBAL_SETPOINT_ROLL) {
        const double half_yaw = atan2(z, w), c = cos(half_yaw), s = sin(half_yaw);
        *yaw = (float)(2.0 * half_yaw);
        *pitch = (float)(2.0 * atan2(c * y - s * x, hypot(w, z)));
        return;
    }
    /* The pitch within 90 degrees, with roll as read; the pitch past
     * vertical at the yaw half a turn away, with half a turn less roll. */
    const double pitch_within = atan2(-r31, cos_pitch), yaw_within = atan2(r21, r11);
    const double pitch_past = (pitch_within < 0.0 ? -half_turn : half_turn) - pitch_within;
    const double yaw_past = ca_gimbal_setpoint_wrap(yaw_within + half_turn);
    bool past = roll > half_turn / 2.0;
    if (reach) {
        const bool within_reached = ca_gimbal_setpoint_reaches(reach, pitch_within, yaw_within);
        const bool past_reached = ca_gimbal_setpoint_reaches(reach, pitch_past, yaw_past);
        if (within_reached != past_reached) past = past_reached;
    }
    *pitch = (float)(past ? pitch_past : pitch_within);
    *yaw = (float)(past ? yaw_past : yaw_within);
}

#endif
