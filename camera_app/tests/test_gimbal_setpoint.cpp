/* ca_gimbal_setpoint_angles: a setpoint without roll reads as the pitch and
 * yaw it was made of, on both sides of straight down and straight up and at
 * every yaw, from q or -q (also with w exactly 0, at a yaw of half a turn),
 * scaled or not; one-degree steps across vertical read as one degree, and
 * every 2 degree step as 2 within float rounding. A setpoint with roll reads
 * as where it points the camera, also near straight down or up, where its
 * roll is still told from a setpoint without; at vertical itself it reads as
 * one without, and with up to half a degree of roll within a quarter of a
 * degree of where it points, to 110 degrees of pitch. Of the two pitch and yaw pairs that point the camera there, it
 * reads as the one the gimbal can reach, through the Z2-Mini's limits on
 * both mountings and other gimbals' ranges, also with a yaw in the earth
 * frame; else as the one nearer its roll. */
#include "camera_app/gimbal_setpoint.h"
#include <assert.h>
#include <initializer_list>
#include <math.h>
#include <stdio.h>

static const double PI = 3.14159265358979323846;
static double rad(double degrees) { return degrees * PI / 180.0; }
static double deg(double radians) { return radians * 180.0 / PI; }
static double wrap_deg(double degrees)
{
    while (degrees > 180.0) degrees -= 360.0;
    while (degrees <= -180.0) degrees += 360.0;
    return degrees;
}

/* A yaw, then a pitch, then a roll, as ArduPilot's Quaternion::from_euler. */
static void quaternion(double roll_deg, double pitch_deg, double yaw_deg, float q[4])
{
    const double cr = cos(rad(roll_deg) / 2), sr = sin(rad(roll_deg) / 2);
    const double cp = cos(rad(pitch_deg) / 2), sp = sin(rad(pitch_deg) / 2);
    const double cy = cos(rad(yaw_deg) / 2), sy = sin(rad(yaw_deg) / 2);
    q[0] = (float)(cr * cp * cy + sr * sp * sy);
    q[1] = (float)(sr * cp * cy - cr * sp * sy);
    q[2] = (float)(cr * sp * cy + sr * cp * sy);
    q[3] = (float)(cr * cp * sy - sr * sp * cy);
}

/* The Euler angles setpoints were read as before: pitch within 90 degrees. */
static void euler(const float q[4], double *pitch, double *yaw)
{
    const double sin_pitch = 2.0 * ((double)q[0] * q[2] - (double)q[3] * q[1]);
    *pitch = deg(asin(fmax(-1.0, fmin(1.0, sin_pitch))));
    *yaw = deg(atan2(2.0 * ((double)q[0] * q[3] + (double)q[1] * q[2]),
                     1.0 - 2.0 * ((double)q[2] * q[2] + (double)q[3] * q[3])));
}

/* Where a pitch and yaw in radians point the camera, and the angle in
 * degrees between two such directions. */
static void pointing(double pitch, double yaw, double axis[3])
{
    axis[0] = cos(pitch) * cos(yaw);
    axis[1] = cos(pitch) * sin(yaw);
    axis[2] = -sin(pitch);
}
static double degrees_between(const double a[3], const double b[3])
{
    const double cross = sqrt(pow(a[1] * b[2] - a[2] * b[1], 2) + pow(a[2] * b[0] - a[0] * b[2], 2) +
                              pow(a[0] * b[1] - a[1] * b[0], 2));
    return deg(atan2(cross, a[0] * b[0] + a[1] * b[1] + a[2] * b[2]));
}

static void read_deg(const float q[4], double *pitch, double *yaw, const struct ca_gimbal_reach *reach = NULL)
{
    float p, y;
    ca_gimbal_setpoint_angles(q, reach, &p, &y);
    *pitch = deg(p);
    *yaw = deg(y);
}

/* A gimbal's range in degrees, as the MAVLink server gives it in radians. */
static struct ca_gimbal_reach range(double pitch_min, double pitch_max, double yaw_min, double yaw_max,
                                    double yaw_offset = 0)
{
    return {rad(pitch_min), rad(pitch_max), rad(yaw_min), rad(yaw_max), rad(yaw_offset)};
}

/* A setpoint made of roll, pitch and yaw reads, with reach, as want_pitch at
 * want_yaw. */
static void check_reach(double roll, double pitch, double yaw, const struct ca_gimbal_reach &reach, double want_pitch,
                        double want_yaw)
{
    float q[4];
    quaternion(roll, pitch, yaw, q);
    double p, y;
    read_deg(q, &p, &y, &reach);
    if (fabs(p - want_pitch) > 0.001 || fabs(wrap_deg(y - want_yaw)) > 0.001) {
        fprintf(stderr, "roll %.2f pitch %.1f yaw %.1f read as pitch %.6f yaw %.6f, not %.1f %.1f\n", roll, pitch,
                yaw, p, y, want_pitch, want_yaw);
        assert(0);
    }
}

/* Within this of the angle given: float rounding of the quaternion. */
static const double EXACT = 0.0005;

static void check(double pitch, double yaw)
{
    float q[4];
    quaternion(0, pitch, yaw, q);
    double p, y;
    read_deg(q, &p, &y);
    if (fabs(p - pitch) > EXACT || fabs(wrap_deg(y - yaw)) > EXACT) {
        fprintf(stderr, "pitch %.3f yaw %.3f read as pitch %.6f yaw %.6f\n", pitch, yaw, p, y);
        assert(0);
    }
    /* -q is the same attitude; a setpoint need not be normalized. */
    const float minus[4] = {-q[0], -q[1], -q[2], -q[3]}, twice[4] = {2 * q[0], 2 * q[1], 2 * q[2], 2 * q[3]};
    double p2, y2;
    read_deg(minus, &p2, &y2);
    assert(fabs(p2 - p) < 1e-6 && fabs(wrap_deg(y2 - y)) < 1e-6);
    read_deg(twice, &p2, &y2);
    assert(fabs(p2 - p) < 1e-6 && fabs(wrap_deg(y2 - y)) < 1e-6);
}

int main(void)
{
    /* Both sides of straight down and straight up, past them to the Z2-Mini's
     * limits, at yaw 0 and turned. */
    const double pitches[] = {-110, -100, -95, -91, -90.5, -90, -89.5, -89, -85, -30, 0,
                              30, 85, 89, 89.5, 90, 90.5, 91, 95, 100, 110};
    const double yaws[] = {0, 30, -30, 90, -90, 145, -145, 179, -179, 180};
    for (double pitch : pitches)
        for (double yaw : yaws) check(pitch, yaw);
    /* Every whole degree of pitch and yaw short of a half turn down or up. */
    for (int pitch = -170; pitch <= 170; pitch++)
        for (int yaw = -180; yaw <= 180; yaw += 5) check(pitch, yaw);

    /* As Euler angles, -110 at yaw 0 read as -70 at yaw 180: the gimbal
     * turned to its yaw limit. */
    {
        float q[4];
        quaternion(0, -110, 0, q);
        double p, y;
        euler(q, &p, &y);
        assert(fabs(p + 70) < EXACT && fabs(fabs(y) - 180) < EXACT);
        read_deg(q, &p, &y);
        assert(fabs(p + 110) < EXACT && fabs(y) < EXACT);
    }

    /* One degree across straight down or up reads as one degree in pitch and
     * none in yaw; every 2 degree step reads as 2 within 0.00002, so it
     * passes the takeover's 2 degrees less 0.01. */
    for (double from : {-90.5, -89.5, 89.5, 90.5}) {
        for (double yaw : {0.0, 40.0, -120.0}) {
            float a[4], b[4];
            const double to = from + (from < 0 ? (from < -90 ? 1 : -1) : (from > 90 ? -1 : 1));
            quaternion(0, from, yaw, a);
            quaternion(0, to, yaw, b);
            double pa, ya, pb, yb;
            read_deg(a, &pa, &ya);
            read_deg(b, &pb, &yb);
            assert(fabs(fabs(pb - pa) - 1) < 0.001 && fabs(wrap_deg(yb - ya)) < 0.001);
        }
    }
    double smallest = 10;
    for (int pitch = -110; pitch <= 98; pitch++) {
        for (int yaw = -180; yaw <= 180; yaw += 15) {
            float a[4], b[4];
            quaternion(0, pitch, yaw, a);
            quaternion(0, pitch + 2, yaw, b);
            double pa, ya, pb, yb;
            read_deg(a, &pa, &ya);
            read_deg(b, &pb, &yb);
            assert(fabs(wrap_deg(yb - ya)) < 0.001);
            smallest = fmin(smallest, pb - pa);
        }
    }
    assert(smallest > 2 - 0.00002);

    /* With roll, a setpoint reads as before: where it points the camera. */
    for (double roll : {5.0, -20.0, 30.0}) {
        for (int pitch = -85; pitch <= 85; pitch += 5) {
            for (int yaw = -175; yaw <= 175; yaw += 25) {
                float q[4];
                quaternion(roll, pitch, yaw, q);
                double p, y, ep, ey;
                read_deg(q, &p, &y);
                euler(q, &ep, &ey);
                assert(fabs(p - ep) < 0.001 && fabs(wrap_deg(y - ey)) < 0.001);
                assert(fabs(p - pitch) < 0.001 && fabs(wrap_deg(y - yaw)) < 0.001);
            }
        }
    }

    /* With roll near straight down or up too: the roll read is the
     * setpoint's own, so the reading is where the camera points, and a step
     * of a fraction of a degree in pitch leaves the yaw where it was. (Read
     * as the turn about x left once the yaw is taken out, the roll shrank
     * near vertical: with 30 degrees of it, -89.2 to -89.4 moved the yaw from
     * 0 to 29.7, and the setpoint read as one without roll.) Near vertical,
     * float rounding of q moves the yaw by about 2e-7 over the pitch's
     * cosine. */
    for (double roll : {1.0, -5.0, 30.0, -60.0}) {
        for (double yaw : {0.0, 40.0, -120.0}) {
            for (double pitch : {-89.9, -89.6, -89.4, -89.3, -89.2, -88.0, -85.8, 85.8, 88.0, 89.2, 89.4, 89.9}) {
                float q[4];
                quaternion(roll, pitch, yaw, q);
                double p, y;
                read_deg(q, &p, &y);
                const double rounding = 0.001 + deg(2e-7 / cos(rad(pitch)));
                if (fabs(p - pitch) > 0.001 || fabs(wrap_deg(y - yaw)) > rounding) {
                    fprintf(stderr, "roll %.1f pitch %.2f yaw %.1f read as pitch %.6f yaw %.6f\n", roll, pitch, yaw,
                            p, y);
                    assert(0);
                }
            }
        }
    }
    {
        float a[4], b[4];
        quaternion(30, -89.2, 0, a);
        quaternion(30, -89.4, 0, b);
        double pa, ya, pb, yb;
        read_deg(a, &pa, &ya);
        read_deg(b, &pb, &yb);
        assert(fabs(pb - pa + 0.2) < 0.001 && fabs(wrap_deg(yb - ya)) < 0.01);
    }
    /* Up to half a degree of roll, a setpoint reads as one without: to 110
     * degrees of pitch, the Z2-Mini's limit on either mounting, within a
     * quarter of a degree of where it points (0.244 at 110 with 0.5). */
    {
        double worst = 0;
        for (int tenths = -10; tenths <= 10; tenths++) {
            for (int pitch = -110; pitch <= 110; pitch++) {
                for (int yaw = -180; yaw < 180; yaw += 5) {
                    float q[4];
                    quaternion(tenths * 0.05, pitch, yaw, q);
                    float p, y;
                    ca_gimbal_setpoint_angles(q, NULL, &p, &y);
                    double made[3], read[3];
                    pointing(rad(pitch), rad(yaw), made);
                    pointing(p, y, read);
                    worst = fmax(worst, degrees_between(made, read));
                }
            }
        }
        if (!(worst < 0.25)) {
            fprintf(stderr, "half a degree of roll read %.4f degrees from where it points\n", worst);
            assert(0);
        }
    }
    /* At vertical itself, roll and yaw are one turn: with 30 degrees of
     * roll, straight down still reads as straight down. */
    {
        float q[4];
        quaternion(30, -90, 0, q);
        double p, y;
        read_deg(q, &p, &y);
        assert(fabs(p + 90) < 0.01 && isfinite(y));
    }

    /* Past vertical with roll: two pitch and yaw pairs point the camera
     * there, the pitch past vertical at its own yaw and the pitch within 90
     * degrees half a turn away. Read as the latter, -110 at yaw 0 with 0.51
     * degree of roll went to -70 at the Z2-Mini's yaw limit, 11.8 degrees
     * off, while 0.49 degree read as -110 at yaw 0.7: a change of roll
     * across half a degree ended the browser's control. Now it reads as the
     * pair the gimbal can reach, also without the limits by its roll, and
     * the two readings are a fraction of a degree apart. */
    const struct ca_gimbal_reach upright = range(-110, 100, -145, 145), inverted = range(-100, 110, -145, 145);
    {
        float a[4], b[4];
        quaternion(0.51, -110, 0, a);
        quaternion(0.49, -110, 0, b);
        double pa, ya, pb, yb;
        for (const struct ca_gimbal_reach *reach : {&upright, (const struct ca_gimbal_reach *)NULL}) {
            read_deg(a, &pa, &ya, reach);
            read_deg(b, &pb, &yb, reach);
            assert(fabs(pa + 110) < 0.001 && fabs(ya) < 0.001);
            assert(fabs(pb - pa) < 0.01 && fabs(wrap_deg(yb - ya)) < 1);
        }
    }
    /* Through the limits, both mountings: the pair the gimbal can reach;
     * where it can reach both or neither, the one nearer the setpoint's
     * roll, which a gimbal that cannot reach it then limits. */
    for (double roll : {0.51, 1.0, -1.0, 2.0, 5.0, -5.0, 30.0, -30.0, 60.0, -60.0}) {
        for (double yaw : {0.0, 30.0, -40.0, 120.0, -145.0}) {
            for (double pitch : {-110.0, -105.0, -100.0, -95.0, -91.0, 91.0, 95.0, 100.0, 105.0, 110.0}) {
                for (const struct ca_gimbal_reach *reach : {&upright, &inverted}) {
                    /* As made, past vertical; the other pair, within 90 degrees. */
                    const double fold_pitch = (pitch < 0 ? -180 : 180) - pitch, fold_yaw = wrap_deg(yaw + 180);
                    const bool made = pitch >= deg(reach->pitch_min) - 0.01 && pitch <= deg(reach->pitch_max) + 0.01,
                               fold = fabs(fold_yaw) <= 145.01;  /* its pitch is within 90 */
                    const bool as_made = made != fold ? made : fabs(roll) < 90;
                    check_reach(roll, pitch, yaw, *reach, as_made ? pitch : fold_pitch, as_made ? yaw : fold_yaw);
                }
            }
        }
    }
    /* Named cases: past vertical at a yaw the Z2-Mini cannot reach, the
     * camera points there from within 90 degrees; within 90 degrees at a yaw
     * reached either way, the pair nearer the roll; past both limits, as
     * made, which the gimbal then limits. */
    check_reach(30, -100, 160, upright, -80, -20);
    check_reach(30, -80, 10, upright, -80, 10);
    check_reach(30, -80, 90, upright, -80, 90);
    check_reach(150, -80, 90, upright, -100, -90);
    check_reach(30, 95, 0, upright, 95, 0);
    check_reach(30, 105, 0, upright, 105, 0);
    check_reach(30, 105, 0, inverted, 105, 0);
    check_reach(1, -110, 0, inverted, -110, 0);
    /* A gimbal that turns all the way round, as the MT11, and one that tilts
     * only to straight down, as the A8: the pair within its pitch range. */
    check_reach(30, -100, 0, range(-90, 90, -180, 180), -80, 180);
    check_reach(30, -100, 0, range(-90, 25, -135, 135), -100, 0);
    check_reach(30, -80, 170, range(-90, 25, -135, 135), -80, 170);
    /* A yaw in the earth frame is checked with the vehicle's yaw taken off:
     * the vehicle at 170 degrees, -100 at earth yaw 0 is at the gimbal's
     * -170, past its limit, so the camera points there from -80 at earth yaw
     * 180, the gimbal's 10. */
    check_reach(30, -100, 0, range(-110, 100, -145, 145, 170), -80, 180);
    check_reach(30, -100, 0, range(-110, 100, -145, 145, 10), -100, 0);
    /* Without roll, as made, whatever the gimbal can reach: such a setpoint
     * is exact, and the pair half a turn away would roll the picture over. */
    check_reach(0, -100, 160, upright, -100, 160);
    check_reach(0, -110, 0, inverted, -110, 0);
    /* Any setpoint with roll, made at random, away from vertical: the pair
     * read points the camera where the setpoint does, and is never one the
     * gimbal cannot reach while the other one it can. */
    {
        const struct ca_gimbal_reach reaches[] = {upright, inverted, range(-90, 25, -135, 135),
                                                  range(-90, 90, -180, 180), range(-110, 100, -145, 145, 170)};
        unsigned long long state = 88172645463325252ULL;
        const auto next = [&state]() {  /* xorshift64, in [-1, 1) */
            state ^= state << 13; state ^= state >> 7; state ^= state << 17;
            return (double)(state >> 11) / (double)(1ULL << 52) - 1.0;
        };
        unsigned checked = 0;
        for (unsigned i = 0; i < 200000; i++) {
            const float q[4] = {(float)next(), (float)next(), (float)next(), (float)next()};
            if (!ca_gimbal_setpoint_valid(q)) continue;
            double w = q[0], x = q[1], y = q[2], z = q[3];
            const double n = sqrt(w * w + x * x + y * y + z * z);
            w /= n; x /= n; y /= n; z /= n;
            const double axis[3] = {1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)};
            const double roll = fabs(atan2(2 * (y * z + w * x), 1 - 2 * (x * x + y * y)));
            if (hypot(axis[0], axis[1]) < 0.01 || fmin(roll, PI - roll) <= CA_GIMBAL_SETPOINT_ROLL) continue;
            const struct ca_gimbal_reach &reach = reaches[i % 5];
            float pf, yf;
            ca_gimbal_setpoint_angles(q, &reach, &pf, &yf);
            const double p = pf, yw = yf;
            double read[3];
            pointing(p, yw, read);
            const double off = degrees_between(axis, read);
            const double other_pitch = (p < 0 ? -PI : PI) - p, other_yaw = ca_gimbal_setpoint_wrap(yw + PI);
            if (off > 0.0001 || (!ca_gimbal_setpoint_reaches(&reach, p, yw) &&
                                 ca_gimbal_setpoint_reaches(&reach, other_pitch, other_yaw))) {
                fprintf(stderr, "q %.6f %.6f %.6f %.6f read %.4f %.4f, %.6f degrees off\n", q[0], q[1], q[2], q[3],
                        deg(p), deg(yw), off);
                assert(0);
            }
            checked++;
        }
        assert(checked > 100000);
    }

    /* q and -q at a yaw of exactly half a turn, with w exactly 0 (-0 in -q):
     * both read +180, as they did as Euler angles. Read by the sign of w
     * alone, -q read -180, and the Z2-Mini went to the other yaw limit. */
    for (double pitch : {-110.0, -60.0, 0.0, 45.0, 100.0}) {
        const float q[4] = {0.0f, (float)-sin(rad(pitch) / 2), 0.0f, (float)cos(rad(pitch) / 2)};
        const float minus[4] = {-q[0], -q[1], -q[2], -q[3]};
        assert(signbit(minus[0]));
        double p, y, p2, y2;
        read_deg(q, &p, &y);
        read_deg(minus, &p2, &y2);
        if (fabs(p - pitch) > EXACT || fabs(y - 180) > EXACT || p2 != p || y2 != y) {
            fprintf(stderr, "pitch %.1f at yaw 180: q read %.6f %.6f, -q %.6f %.6f\n", pitch, p, y, p2, y2);
            assert(0);
        }
    }
    {
        const float q[4][4] = {{0, 0, 0, 1}, {0, 0, 0, -1}, {-0.0f, 0, 0, 1}, {-0.0f, -0.0f, -0.0f, -1}};
        for (const auto &one : q) {
            double p, y;
            read_deg(one, &p, &y);
            assert(fabs(p) < EXACT && fabs(y - 180) < EXACT);
        }
    }

    /* Nothing to read. */
    {
        const float zero[4] = {0, 0, 0, 0}, nan[4] = {1, NAN, 0, 0};
        float p, y;
        ca_gimbal_setpoint_angles(zero, NULL, &p, &y);
        assert(isnan(p) && isnan(y) && !ca_gimbal_setpoint_valid(zero));
        ca_gimbal_setpoint_angles(nan, &upright, &p, &y);
        assert(isnan(p) && isnan(y) && !ca_gimbal_setpoint_valid(nan));
    }

    printf("PASS gimbal setpoints: without roll exact past straight down and up (-110 is -110 at yaw 0, not -70 "
           "at 180), from q or -q, also at yaw 180 with w 0, scaled; 1 degree across vertical reads 1 degree; every "
           "2 degree step at least %.5f; up to half a degree of roll, within 0.25 degree of where it points to 110 "
           "of pitch; with roll, where the camera points, also within a degree of vertical, as the pair the gimbal "
           "reaches through its limits, else nearer its roll\n", smallest);
    return 0;
}
