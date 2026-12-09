#pragma once
#include <stdint.h>
#include "cube_math.h"
#include "settings.h"

struct ImuSample {
    Quat q;             // ориентация из DMP
    Vec3 lin_acc;       // линейное ускорение без гравитации, g (оси платы)
    float lin_acc_g;    // его модуль
};

// Шина I2C и проверка связи с MPU6050
bool imu_hw_init();
// Запуск DMP с заданными офсетами (DMP сбрасывает датчик, поэтому офсеты ставятся после)
bool imu_dmp_start(const ImuOffsets &offsets);
// true, если пришёл новый пакет
bool imu_read(ImuSample *out);
// Перезапуск датчика и DMP с теми же офсетами (если пакеты перестали приходить)
bool imu_recover();
// Сколько раз пришлось сбрасывать FIFO (битые данные) — для диагностики
uint32_t imu_reset_count();

// --- Для калибровки (DMP выключен) ---
void imu_prepare_raw();                     // ±250°/с, ±2g, ФНЧ 42 Гц
void imu_read_raw(int16_t accel[3], int16_t gyro[3]);
void imu_get_offsets(ImuOffsets *out);
void imu_set_offsets(const ImuOffsets &offsets);
