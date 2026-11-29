#ifndef IMU_EVENT_DETECTOR_H
#define IMU_EVENT_DETECTOR_H

#include <stdint.h>

#include "imu_types.h"

/* Event values are independent bits, so one sample may report several. */
typedef enum {
    IMU_EVENT_NONE      = 0,
    IMU_EVENT_FREE_FALL = 1u << 0,
    IMU_EVENT_MOTION    = 1u << 1,
    IMU_EVENT_IMPACT    = 1u << 2,
} imu_event_t;

typedef uint8_t imu_event_mask_t;

void event_detector_init(void);

/*
 * Process one valid acceleration sample and its bias-corrected gyro sample.
 * Acceleration is in m/s^2, gyro in degrees/s, and timestamp_ms is uptime.
 * Returns a bitmask of events that started on this sample, or NONE.
 */
imu_event_mask_t event_detector_process(const imu_data_t *accel,
                                        const imu_data_t *corrected_gyro,
                                        int64_t timestamp_ms);

#endif /* IMU_EVENT_DETECTOR_H */
