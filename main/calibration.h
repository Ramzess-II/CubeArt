#pragma once
#include "settings.h"

// Калибровка MPU6050: ждёт, пока куб положат на стол неподвижно, подбирает офсеты
// гироскопа и акселерометра и сохраняет их в NVS. Показывает ход на светодиодах.
void calibration_run(ImuOffsets *out);
