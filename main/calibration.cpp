#include "calibration.h"

#include <math.h>
#include <stdlib.h>
#include "config.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "imu.h"
#include "leds.h"
#include "power.h"

static const char *TAG = "calib";

static constexpr Color CALIB_COLOR = {0, 180, 255};
static constexpr Color MOVED_COLOR = {255, 120, 0};
static constexpr int32_t ONE_G_RAW = 16384;     // ±2g

static uint32_t now_ms() { return xTaskGetTickCount() * portTICK_PERIOD_MS; }

struct Range {
    int16_t lo[6], hi[6];
    void reset() { for (int i = 0; i < 6; i++) { lo[i] = INT16_MAX; hi[i] = INT16_MIN; } }
    void add(const int16_t a[3], const int16_t g[3]) {
        for (int i = 0; i < 3; i++) {
            if (a[i] < lo[i]) lo[i] = a[i];
            if (a[i] > hi[i]) hi[i] = a[i];
            if (g[i] < lo[i + 3]) lo[i + 3] = g[i];
            if (g[i] > hi[i + 3]) hi[i + 3] = g[i];
        }
    }
    bool still() const {
        for (int i = 0; i < 3; i++) {
            if (hi[i] - lo[i] > CALIB_STILL_ACCEL_RAW) return false;
            if (hi[i + 3] - lo[i + 3] > CALIB_STILL_GYRO_RAW) return false;
        }
        return true;
    }
};

// Пульсирующий экран «положи меня на стол»
static void wait_until_still() {
    Range r;
    r.reset();
    uint32_t window_start = now_ms();
    uint32_t last_log = 0;
    while (true) {
        power_poll_button();

        int16_t a[3], g[3];
        imu_read_raw(a, g);
        r.add(a, g);
        if (!r.still()) {
            if (now_ms() - last_log > 2000) {
                last_log = now_ms();
                ESP_LOGW(TAG, "жду покоя, размах: accel %d %d %d, gyro %d %d %d",
                         r.hi[0] - r.lo[0], r.hi[1] - r.lo[1], r.hi[2] - r.lo[2],
                         r.hi[3] - r.lo[3], r.hi[4] - r.lo[4], r.hi[5] - r.lo[5]);
            }
            r.reset();
            window_start = now_ms();
        } else if (now_ms() - window_start >= CALIB_STILL_TIME_MS) {
            return;
        }

        float pulse = 0.5f + 0.5f * sinf(now_ms() * 2.0f * (float)M_PI / 1200.0f);
        fill_all_faces({0, (uint8_t)(CALIB_COLOR.g * pulse), (uint8_t)(CALIB_COLOR.b * pulse)});
        leds_show_now(BRIGHT_SERVICE);
        vTaskDelay(pdMS_TO_TICKS(FRAME_DELAY_MS));
    }
}

// Средние значения за CALIB_SAMPLES отсчётов. false, если куб сдвинули.
static bool measure(int32_t mean_a[3], int32_t mean_g[3]) {
    // После записи офсетов фильтр датчика (DLPF) ещё несколько мс выдаёт старые
    // значения: без паузы скачок выглядит как «куб сдвинули», и калибровка зацикливается.
    vTaskDelay(pdMS_TO_TICKS(CALIB_SETTLE_MS));
    int16_t skip_a[3], skip_g[3];
    for (int n = 0; n < 10; n++) {
        imu_read_raw(skip_a, skip_g);
        esp_rom_delay_us(5000);
    }

    int32_t sum[6] = {0};
    Range r;
    r.reset();
    for (int n = 0; n < CALIB_SAMPLES; n++) {
        int16_t a[3], g[3];
        imu_read_raw(a, g);
        r.add(a, g);
        for (int i = 0; i < 3; i++) { sum[i] += a[i]; sum[i + 3] += g[i]; }
        esp_rom_delay_us(5000);   // датчик выдаёт 200 Гц
    }
    vTaskDelay(1);                // даём поработать остальным задачам
    if (!r.still()) {
        ESP_LOGW(TAG, "размах: accel %d %d %d, gyro %d %d %d (порог %d / %d)",
                 r.hi[0] - r.lo[0], r.hi[1] - r.lo[1], r.hi[2] - r.lo[2],
                 r.hi[3] - r.lo[3], r.hi[4] - r.lo[4], r.hi[5] - r.lo[5],
                 CALIB_STILL_ACCEL_RAW, CALIB_STILL_GYRO_RAW);
        return false;
    }
    for (int i = 0; i < 3; i++) {
        mean_a[i] = sum[i] / CALIB_SAMPLES;
        mean_g[i] = sum[i + 3] / CALIB_SAMPLES;
    }
    return true;
}

static void show_progress(int step, int total) {
    int lit = (step * FACES_COUNT + total - 1) / total;
    for (int f = 0; f < FACES_COUNT; f++) fill_face_solid(f, f < lit ? CALIB_COLOR : Color{0, 20, 30});
    leds_show_now(BRIGHT_SERVICE);
}

static void flash(Color c, int times) {
    for (int i = 0; i < times; i++) {
        fill_all_faces(c);
        leds_show_now(BRIGHT_SERVICE);
        vTaskDelay(pdMS_TO_TICKS(150));
        fill_all_faces(BLACK);
        leds_show_now(BRIGHT_SERVICE);
        vTaskDelay(pdMS_TO_TICKS(150));
    }
}

// Один проход: подбор офсетов, пока куб неподвижен. false, если куб сдвинули.
static bool try_calibrate(ImuOffsets *ofs) {
    imu_get_offsets(ofs);                 // в регистрах акселерометра заводские значения
    ofs->gyro[0] = ofs->gyro[1] = ofs->gyro[2] = 0;
    imu_set_offsets(*ofs);

    int gravity_axis = -1;
    int32_t gravity_sign = 1;

    for (int it = 0; it < CALIB_ITERATIONS; it++) {
        show_progress(it, CALIB_ITERATIONS);

        int32_t a[3], g[3];
        if (!measure(a, g)) return false;

        if (gravity_axis < 0) {           // на какой грани лежит куб
            gravity_axis = 0;
            for (int i = 1; i < 3; i++) if (abs(a[i]) > abs(a[gravity_axis])) gravity_axis = i;
            gravity_sign = a[gravity_axis] >= 0 ? 1 : -1;
        }

        bool converged = true;
        for (int i = 0; i < 3; i++) {
            int32_t target = (i == gravity_axis) ? gravity_sign * ONE_G_RAW : 0;
            int32_t err_a = a[i] - target;
            int32_t err_g = g[i];
            // Регистр акселерометра: шкала ±16g (8 LSB шкалы ±2g на единицу)
            // Регистр гироскопа: шкала ±1000°/с (4 LSB шкалы ±250°/с на единицу)
            ofs->accel[i] -= (int16_t)lroundf(err_a / 8.0f);
            ofs->gyro[i] -= (int16_t)lroundf(err_g / 4.0f);
            if (abs(err_a) > 16 || abs(err_g) > 4) converged = false;
        }
        imu_set_offsets(*ofs);
        ESP_LOGI(TAG, "проход %d: accel %ld %ld %ld, gyro %ld %ld %ld", it,
                 (long)a[0], (long)a[1], (long)a[2], (long)g[0], (long)g[1], (long)g[2]);
        if (converged && it >= 2) break;
    }
    return true;
}

void calibration_run(ImuOffsets *out) {
    ESP_LOGI(TAG, "калибровка: положите куб на стол");
    imu_prepare_raw();
    while (true) {
        wait_until_still();
        if (try_calibrate(out)) break;
        ESP_LOGW(TAG, "куб сдвинули, начинаю заново");
        flash(MOVED_COLOR, 2);
    }
    settings_save_imu_offsets(*out);
    ESP_LOGI(TAG, "готово: accel %d %d %d, gyro %d %d %d",
             out->accel[0], out->accel[1], out->accel[2], out->gyro[0], out->gyro[1], out->gyro[2]);
    show_progress(1, 1);
    vTaskDelay(pdMS_TO_TICKS(200));
    flash(GREEN, 3);
}
