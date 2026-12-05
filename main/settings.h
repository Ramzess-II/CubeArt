#pragma once
#include <stdint.h>

// Офсеты MPU6050 в формате регистров
struct ImuOffsets {
    int16_t accel[3];
    int16_t gyro[3];
};

void settings_init();

bool settings_load_mode(uint8_t *mode);
void settings_save_mode(uint8_t mode);

bool settings_load_imu_offsets(ImuOffsets *out);
void settings_save_imu_offsets(const ImuOffsets &offsets);
