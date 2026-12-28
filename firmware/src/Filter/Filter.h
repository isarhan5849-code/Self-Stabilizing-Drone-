#pragma once
#include "IMU/IMU.h"

typedef struct {
    float roll, pitch, yaw;      // degrees (filtered angle)
    float roll_rate, pitch_rate, yaw_rate;   // deg/s (bias-corrected gyro)
    float total_g_force; // g (total acceleration magnitude)
    float q0, q1, q2, q3; // quaternion components
    float ix, iy, iz; // integral terms for Mahony filter

} attitude_t;

void Smoothed_Rotation_Rates(imu_data_t *imu_data, attitude_t *out);
void Calculate_total_g(imu_data_t *imu_data, attitude_t *out);
void Filter_Init(attitude_t *out);
void calculate_displacement( imu_data_t *imu_data, attitude_t *out, float dt, float *displacement);
void Filter_Update(imu_data_t *imu_data, attitude_t *out, float dt);