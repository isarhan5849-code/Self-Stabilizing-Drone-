//// Note, This looks AI, AI did not code any of this, however, I did get confused by my terrible organization and I had claude regoranize the code to help with my understanding, not vibe coded, just terrible organization.
// Filter.c
// Drone filter: total g-force, smoothed gyro rates, orientation (Mahony), displacement.
// I don't know what I am doing, if someone in the future is reading this, I am so sorry

#include "Filter.h"
#include <math.h>

// ---------- constants ----------
#define DEG2RAD     0.01745329251994329576923690768489f
#define RAD2DEG     57.295779513082320876798154814105f
#define GYRO_ALPHA  0.5f
#define KP          2.0f
#define KI          0.005f
#define G_Min       0.85f
#define G_Max       1.15f

// ---------- file-level state ----------
static float roll, pitch;

// ---------- init ----------
void Filter_Init(attitude_t *out) {
    roll = 0.0f;
    pitch = 0.0f;
    out->roll = roll;
    out->pitch = pitch;
    out->roll_rate = 0.0f;
    out->pitch_rate = 0.0f;
    out->yaw_rate = 0.0f;
    out->total_g_force = 0.0f;
    out->q0 = 1.0f;
    out->q1 = 0.0f;
    out->q2 = 0.0f;
    out->q3 = 0.0f;
    out->ix = 0.0f;
    out->iy = 0.0f;
    out->iz = 0.0f;
}

// ---------- helpers ----------
void Calculate_total_g(imu_data_t *imu_data, attitude_t *out) {
    out->total_g_force = sqrtf(imu_data->ax * imu_data->ax + imu_data->ay * imu_data->ay + imu_data->az * imu_data->az);
}

void Smoothed_Rotation_Rates(imu_data_t *imu_data, attitude_t *out) {
    out->roll_rate  = GYRO_ALPHA * out->roll_rate  + (1 - GYRO_ALPHA) * imu_data->gx;
    out->pitch_rate = GYRO_ALPHA * out->pitch_rate + (1 - GYRO_ALPHA) * imu_data->gy;
    out->yaw_rate   = GYRO_ALPHA * out->yaw_rate   + (1 - GYRO_ALPHA) * imu_data->gz;
}

// ---------- main update (Mahony) ----------
void Filter_Update(imu_data_t *imu_data, attitude_t *out, float dt) {
    Calculate_total_g(imu_data, out);

    float ex = 0.0f, ey = 0.0f, ez = 0.0f;   // stays 0 if the gate is closed

    if (out->total_g_force > G_Min && out->total_g_force < G_Max) {
        float ax_n = imu_data->ax / out->total_g_force;
        float ay_n = imu_data->ay / out->total_g_force;
        float az_n = imu_data->az / out->total_g_force;

        float vx = 2.0f * (out->q1 * out->q3 - out->q0 * out->q2);
        float vy = 2.0f * (out->q0 * out->q1 + out->q2 * out->q3);
        float vz = out->q0 * out->q0 - out->q1 * out->q1 - out->q2 * out->q2 + out->q3 * out->q3;

        ex = ay_n * vz - az_n * vy;
        ey = az_n * vx - ax_n * vz;
        ez = ax_n * vy - ay_n * vx;
    }
     out->ix += KI * ex * dt;
     out->iy += KI * ey * dt;
     out->iz += KI * ez * dt;

     float gx =imu_data->gx*DEG2RAD + KP * ex + out->ix;
     float gy =imu_data->gy*DEG2RAD + KP * ey + out->iy;
     float gz =imu_data->gz*DEG2RAD + KP * ez + out->iz;

    gx *=(dt*.5f);
    gy *=(dt*.5f);
    gz *=(dt*.5f);
    float qa = out->q0, qb = out->q1, qc = out->q2;
    out->q0 += -qb * gx - qc * gy - out->q3 * gz;
    out->q1 += qa * gx + qc * gz - out->q3 * gy;
    out->q2 += qa * gy - qb * gz + out->q3 * gx;
    out->q3 += qa * gz + qb * gy - qc * gx;

    float n = sqrtf(out->q0 * out->q0 + out->q1 * out->q1 + out->q2 * out->q2 + out->q3 * out->q3);
    out->q0 /= n;
    out->q1 /= n;
    out->q2 /= n;
    out->q3 /= n;
    // TODO stage 5: rotate the quaternion
    // TODO stage 6: normalize the quaternion
    // TODO: call Smoothed_Rotation_Rates, and roll/pitch from the quaternion for logging
}

// ---------- displacement (needs rewrite later) ----------
void calculate_displacement(attitude_t *out, float dt, float *displacement) {
    // Assuming out->total_g_force is in g's, convert to m/s^2
    float total_acceleration = out->total_g_force * 9.81f;

    // Integrate acceleration to get velocity
    static float velocity = 0.0f;
    velocity += total_acceleration * dt;

    // Integrate velocity to get displacement
    displacement[0] += velocity * dt; // x-axis displacement
    displacement[1] += velocity * dt; // y-axis displacement
    displacement[2] += velocity * dt; // z-axis displacement
}