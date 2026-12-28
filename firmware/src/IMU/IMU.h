#pragma once
#include <stdbool.h>

typedef struct {
    float ax, ay, az;   // g
    float gx, gy, gz;   // deg/s
} imu_data_t;

bool IMU_INIT(void);
bool imu_calibrate(void);
bool IMU_main(imu_data_t *out);