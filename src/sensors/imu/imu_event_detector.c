#include "imu_event_detector.h"

#include <math.h>
#include <stddef.h>
#include <stdbool.h>

#define GRAVITY_M_S2                    9.80665f
#define FREE_FALL_ACCEL_G               0.20f
#define FREE_FALL_DURATION_MS           100
#define FREE_FALL_REARM_ACCEL_G         0.80f
#define FREE_FALL_REARM_MS              200
#define IMPACT_ACCEL_G                  3.50f
#define IMPACT_REARM_ACCEL_G            3.00f
#define IMPACT_REARM_MS                 300
#define IMPACT_COOLDOWN_MS              500
#define MOTION_ACCEL_DELTA_G            0.30f
#define MOTION_GYRO_DPS                 25.0f
#define MOTION_DURATION_MS              500
#define MOTION_REARM_MS                 250
#define MAX_SAMPLE_INTERVAL_MS          250

typedef struct {
    bool active;
    bool armed;
    int64_t started_ms;
} timed_detector_t;

static timed_detector_t free_fall;
static timed_detector_t motion;
static bool impact_armed;
static int64_t impact_last_ms;
static bool impact_rearm_active;
static int64_t impact_rearm_started_ms;
static int64_t last_sample_ms;
static bool have_last_sample;

static bool finite_imu(const imu_data_t *sample)
{
    return sample != NULL &&
           isfinite(sample->accel_x) && isfinite(sample->accel_y) &&
           isfinite(sample->accel_z) && isfinite(sample->gyro_x) &&
           isfinite(sample->gyro_y) && isfinite(sample->gyro_z);
}

static void timed_condition_update(timed_detector_t *detector,
                                   bool condition,
                                   int64_t now_ms,
                                   int64_t duration_ms,
                                   imu_event_mask_t event,
                                   imu_event_mask_t *events)
{
    if (condition) {
        if (detector->armed) {
            if (!detector->active) {
                detector->started_ms = now_ms;
            }
            detector->active = true;
            if (now_ms - detector->started_ms >= duration_ms) {
                *events |= event;
                detector->armed = false;
                detector->active = false;
            }
        }
    } else {
        detector->active = false;
        detector->started_ms = 0;
    }
}

void event_detector_init(void)
{
    free_fall = (timed_detector_t){ .armed = true };
    motion = (timed_detector_t){ .armed = true };
    impact_armed = true;
    impact_last_ms = 0;
    impact_rearm_active = false;
    impact_rearm_started_ms = 0;
    last_sample_ms = 0;
    have_last_sample = false;
}

imu_event_mask_t event_detector_process(const imu_data_t *accel,
                                        const imu_data_t *corrected_gyro,
                                        int64_t timestamp_ms)
{
    imu_event_mask_t events = IMU_EVENT_NONE;
    float ax, ay, az, gx, gy, gz;
    float accel_total_g, gyro_total;
    bool free_fall_condition;
    bool motion_condition;

    if (!finite_imu(accel) || !finite_imu(corrected_gyro) || timestamp_ms < 0) {
        free_fall.active = motion.active = false;
        free_fall.started_ms = motion.started_ms = 0;
        impact_rearm_active = false;
        impact_rearm_started_ms = 0;
        last_sample_ms = 0;
        have_last_sample = false;
        return IMU_EVENT_NONE;
    }

    if (have_last_sample &&
        (timestamp_ms <= last_sample_ms ||
         timestamp_ms - last_sample_ms > MAX_SAMPLE_INTERVAL_MS)) {
        free_fall.active = motion.active = false;
        free_fall.started_ms = motion.started_ms = 0;
        impact_rearm_active = false;
        impact_rearm_started_ms = 0;
    }
    last_sample_ms = timestamp_ms;
    have_last_sample = true;

    ax = accel->accel_x;
    ay = accel->accel_y;
    az = accel->accel_z;
    gx = corrected_gyro->gyro_x;
    gy = corrected_gyro->gyro_y;
    gz = corrected_gyro->gyro_z;

    accel_total_g = sqrtf(ax * ax + ay * ay + az * az) / GRAVITY_M_S2;
    gyro_total = sqrtf(gx * gx + gy * gy + gz * gz);
    if (!isfinite(accel_total_g) || !isfinite(gyro_total)) {
        free_fall.active = motion.active = false;
        free_fall.started_ms = motion.started_ms = 0;
        impact_rearm_active = false;
        impact_rearm_started_ms = 0;
        return IMU_EVENT_NONE;
    }

    free_fall_condition = accel_total_g < FREE_FALL_ACCEL_G;
    if (free_fall.armed) {
        timed_condition_update(&free_fall, free_fall_condition,
                               timestamp_ms, FREE_FALL_DURATION_MS,
                               IMU_EVENT_FREE_FALL, &events);
    } else if (accel_total_g >= FREE_FALL_REARM_ACCEL_G) {
        if (!free_fall.active) {
            free_fall.active = true;
            free_fall.started_ms = timestamp_ms;
        } else if (timestamp_ms - free_fall.started_ms >= FREE_FALL_REARM_MS) {
            free_fall.armed = true;
            free_fall.active = false;
            free_fall.started_ms = 0;
        }
    } else {
        free_fall.active = false;
        free_fall.started_ms = 0;
    }

    motion_condition = fabsf(accel_total_g - 1.0f) > MOTION_ACCEL_DELTA_G ||
                       gyro_total > MOTION_GYRO_DPS;
    if (motion.armed) {
        timed_condition_update(&motion, motion_condition,
                               timestamp_ms, MOTION_DURATION_MS,
                               IMU_EVENT_MOTION, &events);
    } else if (!motion_condition) {
        if (!motion.active) {
            motion.active = true;
            motion.started_ms = timestamp_ms;
        } else if (timestamp_ms - motion.started_ms >= MOTION_REARM_MS) {
            motion.armed = true;
            motion.active = false;
            motion.started_ms = 0;
        }
    } else {
        motion.active = false;
        motion.started_ms = 0;
    }

    if (impact_armed && accel_total_g > IMPACT_ACCEL_G) {
        events |= IMU_EVENT_IMPACT;
        impact_armed = false;
        impact_last_ms = timestamp_ms;
        impact_rearm_active = false;
    } else if (!impact_armed && accel_total_g < IMPACT_REARM_ACCEL_G) {
        if (!impact_rearm_active) {
            impact_rearm_active = true;
            impact_rearm_started_ms = timestamp_ms;
        }
        if (timestamp_ms - impact_last_ms >= IMPACT_COOLDOWN_MS &&
            timestamp_ms - impact_rearm_started_ms >= IMPACT_REARM_MS) {
            impact_armed = true;
            impact_rearm_active = false;
            impact_rearm_started_ms = 0;
        }
    } else {
        impact_rearm_active = false;
        impact_rearm_started_ms = 0;
    }

    return events;
}
