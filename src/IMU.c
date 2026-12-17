// IMU Header File main code
// I don't know what I am doing, if someone in the future is reading this, I am so sorry
#pragma once
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
// Settings
static const i2c_port_num_t i2c_port = -1; // idk its just choosing 
static const gpio_num_t sda = 21; // hey I know what im writing
static const gpio_num_t scl = 22; // this too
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
// int16_t ax_raw = (int16_t)(ACCEL_DATA_XLOW (its output) << 8 | ACEEL_DATA_XHIGH (its output)) 
// If I forget to move this, while writing this I got distracted on why it comes across as two sets of 8 bits and how to combine those and wrote this like a dumbass and im keeping it here for when I need it
//instead of looking through search histories. 

void IMU_main(void)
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
        abort();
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
        abort();
    };
    //superloop
    while(1){
        reg = ACCEL_DATA_XHIGH;
        esp_ret = i2c_master_transmit_receive(imu_dev, &reg, 1, data, 12, -1 );
        if (esp_ret != ESP_OK) {
            printf("Error: Failed to read IMU Data \r\n");
            continue;
        }
    }
//ax_raw = (int16_t)((data[0] << 8) | data[1]);
//ay_raw = (int16_t)((data[2] << 8) | data[3]);
//az_raw = (int16_t)((data[4] << 8) | data[5]);
//gx_raw = (int16_t)((data[6] << 8) | data[7]);
//gy_raw = (int16_t)((data[8] << 8) | data[9]);
//gz_raw = (int16_t)((data[10] << 8) | data[11]);


