#ifndef VISION_LAUNCH_H
#define VISION_LAUNCH_H
#include <math.h>
#include <stdint.h>
#include <string.h>
#include "motion_config.h"

/* Pure policy: no timers, no motor writes. Mechanical alignment is not time.
 * 40 mm/s is a commissioning bound on the geometric transverse component,
 * not a measured slip/traction bound. Enforced against the worst active wheel.
 * >15 deg still requires pre-steering. Preserve the ordinary motion governor. */
#define VISION_TRANSVERSE_REFERENCE_MM_S 40.0f
/* Release uses -Ofast: do not let finite-math assumptions erase validation. */
static inline int vision_launch_finite(float v)
{
    uint32_t bits; memcpy(&bits, &v, sizeof(bits));
    return (bits & 0x7f800000U) != 0x7f800000U;
}
static inline float vision_alignment_cap(float error_deg, float trim)
{
    if (!vision_launch_finite(error_deg) || !vision_launch_finite(trim) || trim <= 0.0f) return 0.0f;
    float e = fabsf(error_deg);
    if (e > 15.0f) return 0.0f;
    float side = sinf(e * 0.01745329252f);
    return fminf(MOTION_CRUISE_MM_S,
        VISION_TRANSVERSE_REFERENCE_MM_S / fmaxf(side * trim, 0.0001f));
}
/* Bits agree with DIAG G: steering, no velocity, speed, yaw. A valid
 * instantaneous velocity needs two genuine odometry samples; a tick is not one. */
static inline uint8_t vision_launch_blockers(uint8_t alignment, uint8_t velocity,
                                            float filtered, float raw, float yaw)
{
    uint8_t b = alignment ? 0U : 1U;
    if (!velocity) b |= 2U;
    if (!vision_launch_finite(filtered) || !vision_launch_finite(raw) ||
        filtered > MOTION_STOP_SPEED_MM_S || raw > MOTION_STOP_SPEED_MM_S) b |= 4U;
    if (!vision_launch_finite(yaw) || fabsf(yaw) > 3.0f) b |= 8U;
    return b;
}
#endif
