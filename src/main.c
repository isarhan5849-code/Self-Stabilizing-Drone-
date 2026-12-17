#include <Arduino.h>

// put function declarations here:
int myFunction(int, int);

void setup() {
  // put your setup code here, to run once:
  int result = myFunction(2, 3);
}

void loop() {
  // put your main code here, to run repeatedly:
}

// put function definitions here:
int myFunction(int x, int y) {
  return x + y;
}    while(1){
        reg = ACCEL_DATA_XHIGH;
        esp_ret = i2c_master_transmit_receive(imu_dev, &reg, 1, data, 12, -1 );
        if (esp_ret != ESP_OK) {
            printf("Error: Failed to read IMU Data \r\n");
            continue;
        }
    ax_raw = (int16_t)((data[0] << 8) | data[1]);
    ay_raw = (int16_t)((data[2] << 8) | data[3]);
    az_raw = (int16_t)((data[4] << 8) | data[5]);
    gx_raw = (int16_t)((data[6] << 8) | data[7]);
    gy_raw = (int16_t)((data[8] << 8) | data[9]);
    gz_raw = (int16_t)((data[10] << 8) | data[11])