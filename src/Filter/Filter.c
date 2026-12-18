// this is the main filter header file, it contains the main filter code for the drone
// it is meant to measure 4 things:
// Total G force Magnitude, Smoothed rotation rates, 3d orientation, and a displacment vector
// I don't know what I am doing, if someone in the future is reading this, I am so sorry


#include "Filter.h"
#include <math.h>

#define RAD2DEG 57.295779513082320876798154814105f
#define GYRO_ALPHA 0.5f

static float roll, pitch;

void Filter_Init(attitude_t *out) {
    roll = 0.0f;
    pitch = 0.0f;
    out->roll = roll;
    out->pitch = pitch;
    out->roll_rate = 0.0f;
    out->pitch_rate = 0.0f;
    out->yaw_rate = 0.0f;
    out->total_g_force = 0.0f;
}

void Calculate_total_g(imu_data_t *imu_data, attitude_t *out) {
    out->total_g_force = sqrtf(imu_data->ax * imu_data->ax + imu_data->ay * imu_data->ay + imu_data->az * imu_data->az);
}

void Smoothed_Rotation_Rates(imu_data_t *imu_data, attitude_t *out) {
    out->roll_rate = GYRO_ALPHA * out->roll_rate + (1 - GYRO_ALPHA) * imu_data->gx;
    out->pitch_rate = GYRO_ALPHA * out->pitch_rate + (1 - GYRO_ALPHA) * imu_data->gy;
    out->yaw_rate = GYRO_ALPHA * out->yaw_rate + (1 - GYRO_ALPHA) * imu_data->gz;
}

void Calculate_Orientation(imu_data_t *imu_data, attitude_t *out) {
    float ax = imu_data->ax;
    float ay = imu_data->ay;
    float az = imu_data->az;

    roll = atan2f(ay, az) * RAD2DEG;
    pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD2DEG;

    out->roll = roll;
    out->pitch = pitch;
}
void calculate_displacement(attitude_t *out, float dt, float *displacement) {
    // Assuming out->total_g_force is in g's, convert to m/s^2
    float total_acceleration = out->total_g_force * 9.81f;

    // Integrate acceleration to get velocity (simple trapezoidal integration)
    static float velocity = 0.0f;
    velocity += total_acceleration * dt;

    // Integrate velocity to get displacement
    displacement[0] += velocity * dt; // x-axis displacement
    displacement[1] += velocity * dt; // y-axis displacement
    displacement[2] += velocity * dt; // z-axis displacement
}