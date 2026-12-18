#include "IMU/IMU.h"
#pragma once

typedef struct {
    float roll, pitch;      // degrees (filtered angle)
    float roll_rate, pitch_rate, yaw_rate;   // deg/s (bias-corrected gyro)
    float total_g_force; // g (total acceleration magnitude)
    
} attitude_t;