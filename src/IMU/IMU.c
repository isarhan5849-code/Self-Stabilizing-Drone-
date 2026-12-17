// IMU Header File main code
// I don't know what I am doing, if someone in the future is reading this, I am so sorry
#pragma once
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include <math.h>
#include "IMU.h"
// Settings
static const i2c_port_num_t i2c_port = -1; // idk its just choosing 
static const gpio_num_t sda = 17; // hey I know what im writing
static const gpio_num_t scl = 18; // this too
static const uint8_t IMU_Adrr = 0x68; // Pulled to ground 1101000
static const uint32_t SCL_Speed_hz = 400000; // standard I guess 
static const uint8_t glitch_ignore = 7;

// constants 
static const uint8_t WHO_AM_I_REG = 0x75;
static const uint8_t ACCEL_DATA_XHIGH = 0x0B;
static const uint8_t ACCEL_DATA_XLOW = 0x0C;
static const uint8_t ACCEL_DATA_YHIGH= 0x0D;
static const uint8_t ACCEL_DATA_YLOW = 0x0E;
static const uint8_t ACCEL_DATA_ZHIGH = 0x0F;
static const uint8_t ACCEL_DATA_ZLOW = 0x10;
static const uint8_t GYRO_DATA_XHIGH = 0x11;
static const uint8_t GYRO_DATA_XLOW = 0x12;
static const uint8_t GYRO_DATA_YHIGH = 0x13;
static const uint8_t GYRO_DATA_YLOW = 0x14;
static const uint8_t GYRO_DATA_ZHIGH = 0x15;
static const uint8_t GYRO_DATA_ZLOW = 0x16;
static const uint8_t GYRO_CONFIG0 = 0x20;
static const uint8_t ACCEL_CONFIG0 = 0x21;
static const float GYRO_LSB = 16.4;\
static const float ACCEL_LSB = 2048.0;
static const uint8_t CAL_SAMPLES = 300;
static float gx_bias, gy_bias, gz_bias;
static const uint8_t PWR_MGMT0 = 0x1F;

bool IMU_INIT(void)
{
    esp_err_t esp_ret;
    i2c_master_bus_handle_t i2c_bus;
    i2c_master_dev_handle_t imu_dev;
    uint8_t reg;
    uint8_t data[12];
    int16_t ax_raw;
    int16_t ay_raw;
    int16_t az_raw;
    int16_t gx_raw;
    int16_t gy_raw;
    int16_t gz_raw;

    //set I2C bus config
    i2c_master_bus_config_t bus_config = {
        .i2c_port = i2c_port,
        .sda_io_num = sda,
        .scl_io_num = scl,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = glitch_ignore,
        .flags.enable_internal_pullup = false
    };

    // Initialize I2C bus
    esp_ret = i2c_new_master_bus(&bus_config, &i2c_bus);
    if (esp_ret != ESP_OK){
        printf("Error: Failed to iniliaze I2C bus\r\n");
        return false;
    }

    // Set I2C device config
    i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_7,
        .device_address = IMU_Adrr,
        .scl_speed_hz = SCL_Speed_hz,
    };
    // Initalize I2C device on bus
    esp_ret = i2c_master_bus_add_device(i2c_bus, &dev_config, &imu_dev);
    if (esp_ret != ESP_OK){
        printf("Error: Failed to initliazed I2c Device\r\n);");
        return false;
    };

    reg = ACCEL_CONFIG0;
    uint8_t val = 0;

    // 1. Read the current ACCEL_CONFIG0 byte so ODR and reserved bits stay intact
    esp_ret = i2c_master_transmit_receive(imu_dev, &reg, 1, &val, 1, -1);
    if (esp_ret != ESP_OK) {
    printf("Error: Failed to read ACCEL_CONFIG0\r\n");
    return false;
    }

    // 2. Clear bits 6:5 (0b01100000), then set ACCEL_UI_FS_SEL = 2 (+-4g)
    val &= ~(0x03 << 5);

    // 3. Write the 2-byte package back to the IMU
    uint8_t write_buf[2] = {ACCEL_CONFIG0, val};
    esp_ret = i2c_master_transmit(imu_dev, write_buf, sizeof(write_buf), -1);
    if (esp_ret != ESP_OK) {
    printf("Error: Failed to write ACCEL_CONFIG0\r\n");
    return false;
    }
    reg = GYRO_CONFIG0;
    val = 0;

    // 1. Read the current GYRO_CONFIG0 byte so GYRO_ODR and reserved bits stay intact
    esp_ret = i2c_master_transmit_receive(imu_dev, &reg, 1, &val, 1, -1);
    if (esp_ret != ESP_OK) {
    printf("Error: Failed to read GYRO_CONFIG0\r\n");
    return false;
    }

    // 2. Clear bits 6:5 (0b01100000), then set GYRO_UI_FS_SEL = 1 (+-2000 deg/s)
    val &= ~(0x03 << 5);
    val |=  (0x01 << 5);

    // 3. Write {register address, updated byte} back to the IMU
    uint8_t gyro_write_buf[2] = {GYRO_CONFIG0, val};
    esp_ret = i2c_master_transmit(imu_dev, gyro_write_buf, sizeof(gyro_write_buf), -1);
    if (esp_ret != ESP_OK) {
    printf("Error: Failed to write GYRO_CONFIG0\r\n");
    return false;
    }
    // turns on the IMU
    write_buf[0] = PWR_MGMT0;
    write_buf[1] = 0x0F;
    esp_ret = i2c_master_transmit(imu_dev, write_buf, sizeof(write_buf), -1);
    if (esp_ret != ESP_OK) {
        printf("Error: Failed to write PWR_MGMT0\r\n");
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(50)); // gives time for the IMU to turn on and stabilize
    return true;
}
static float gx_bias, gy_bias, gz_bias;

bool IMU_Calibrate(void)
{
static i2c_master_bus_handle_t i2c_bus;
static i2c_master_dev_handle_t imu_dev;
uint8_t reg = GYRO_DATA_XHIGH;
uint8_t d[6];
float sx = 0, sy = 0, sz = 0;

vTaskDelay(pdMS_TO_TICKS(100));

 for (int i = 0; i < CAL_SAMPLES; i++) {
    if (i2c_master_transmit_receive(imu_dev, &reg, 1, d, 6, 100) != ESP_OK) {
            return false;
        }
    float x = (int16_t)((d[0] << 8) | d[1]) / GYRO_LSB;
    float y = (int16_t)((d[2] << 8) | d[3]) / GYRO_LSB;
    float z = (int16_t)((d[4] << 8) | d[5]) / GYRO_LSB;
    if (fabsf(x) >10 || fabsf(y)>10 || fabsf (z)>10){
        return false;
        }
    sx =+ x; sy =+ y; sz =+ z;
    vTaskDelay(pdMS_TO_TICKS(10));
}
gx_bias = sx / CAL_SAMPLES;
gy_bias = sy / CAL_SAMPLES;
gz_bias = sz / CAL_SAMPLES;
return true;
}

bool IMU_main(imu_data_t *out){
    // settings / constants / variables 
    esp_err_t esp_ret;
    i2c_master_bus_handle_t i2c_bus;
    i2c_master_dev_handle_t imu_dev;
    uint8_t reg;
    uint8_t data[12];
    int16_t ax_raw;
    int16_t ay_raw;
    int16_t az_raw;
    int16_t gx_raw;
    int16_t gy_raw;
    int16_t gz_raw;
    // super loop
    while(1){
    reg = ACCEL_DATA_XHIGH;
    esp_ret = i2c_master_transmit_receive(imu_dev, &reg, 1, data, 12, -1 );
    if (esp_ret != ESP_OK) {
        printf("Error: Failed to read IMU Data \r\n");
        return false;
    }
    ax_raw = (int16_t)((data[0] << 8) | data[1]);
    ay_raw = (int16_t)((data[2] << 8) | data[3]);
    az_raw = (int16_t)((data[4] << 8) | data[5]);
    gx_raw = (int16_t)((data[6] << 8) | data[7]);
    gy_raw = (int16_t)((data[8] << 8) | data[9]);
    gz_raw = (int16_t)((data[10] << 8) | data[11]);

    out->ax = (ax_raw / ACCEL_LSB);
    out->ay = (ay_raw / ACCEL_LSB);
    out->az = (az_raw / ACCEL_LSB);
    out->gx = (gx_raw / GYRO_LSB) - gx_bias;
    out->gy = (gy_raw / GYRO_LSB) - gy_bias;
    out->gz = (gz_raw / GYRO_LSB) - gz_bias;

}
}


  
