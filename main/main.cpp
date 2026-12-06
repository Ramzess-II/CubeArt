// ============================================================================
//  CubeArt — светодиодный куб на ESP32-C3 + MPU6050
// ============================================================================
#include <math.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "button.h"
#include "calibration.h"
#include "config.h"
#include "geometry.h"
#include "imu.h"
#include "leds.h"
#include "led_map_test.h"
#include "modes.h"
#include "power.h"
#include "settings.h"

static const char *TAG = "cube";

enum ErrorCode { ERR_IMU_NOT_FOUND = 1, ERR_DMP_INIT = 2 };

static uint32_t now_ms() { return xTaskGetTickCount() * portTICK_PERIOD_MS; }

// Мигающий красный код ошибки (точки как на кубике) ~2 секунды
static void show_error(ErrorCode code) {
    uint32_t start = now_ms();
    while (now_ms() - start < 2000) {
        power_poll_button();
        bool on = ((now_ms() - start) / 500) % 2 == 0;
        draw_digit_all_faces(on ? code : 0, RED);
        leds_show_now(BRIGHT_SERVICE);
        vTaskDelay(pdMS_TO_TICKS(FRAME_DELAY_MS));
    }
}

// Кнопку, которой включили куб, держат дольше CALIB_HOLD_MS → калибровка.
// После LONG_PRESS_MS грани по очереди загораются, показывая прогресс.
static bool calibration_requested_at_boot() {
    uint32_t start = now_ms();
    ESP_LOGI(TAG, "старт, кнопка нажата: %d", (int)button_is_pressed());
    while (button_is_pressed()) {
        uint32_t held = now_ms() - start;
        if (held >= CALIB_HOLD_MS) {
            fill_all_faces({0, 180, 255});
            leds_show_now(BRIGHT_SERVICE);
            ESP_LOGI(TAG, "удержание %d мс — калибровка, жду отпускания кнопки", CALIB_HOLD_MS);
            // Если кнопка «нажата» и дальше — линия залипла (например, при питании от USB):
            // не ждём вечно и калибровку не запускаем.
            uint32_t wait_start = now_ms();
            while (button_is_pressed()) {
                if (now_ms() - wait_start > BUTTON_STUCK_MS) {
                    ESP_LOGW(TAG, "кнопка не отпускается %d мс — считаю, что линия залипла", BUTTON_STUCK_MS);
                    return false;
                }
                vTaskDelay(pdMS_TO_TICKS(BUTTON_POLL_MS));
            }
            return true;
        }
        if (held > LONG_PRESS_MS) {
            int lit = (held - LONG_PRESS_MS) * FACES_COUNT / (CALIB_HOLD_MS - LONG_PRESS_MS);
            for (int f = 0; f < FACES_COUNT; f++) fill_face_solid(f, f < lit ? Color{0, 180, 255} : BLACK);
            leds_show_now(BRIGHT_SERVICE);
        }
        vTaskDelay(pdMS_TO_TICKS(BUTTON_POLL_MS));
    }
    return false;
}

static void start_imu(bool force_calibration) {
    ESP_LOGI(TAG, "инициализация IMU (калибровка по кнопке: %d)", (int)force_calibration);
    while (!imu_hw_init()) show_error(ERR_IMU_NOT_FOUND);

    ImuOffsets offsets;
    bool have_offsets = settings_load_imu_offsets(&offsets);
    if (force_calibration || !have_offsets) {
        calibration_run(&offsets);
    } else {
        ESP_LOGI(TAG, "офсеты из NVS: accel %d %d %d, gyro %d %d %d", offsets.accel[0], offsets.accel[1],
                 offsets.accel[2], offsets.gyro[0], offsets.gyro[1], offsets.gyro[2]);
    }

    while (!imu_dmp_start(offsets)) {
        show_error(ERR_DMP_INIT);
        while (!imu_hw_init()) show_error(ERR_IMU_NOT_FOUND);
    }
}

static void task_cube(void *) {
    start_imu(calibration_requested_at_boot());

    static GravityMode gravity;
    static DiceMode dice(false);
    static DiceMode backgammon(true);
    static YesNoMode yesno;
    static SnakeMode snake;
    static LampMode lamp;
    static LevelMode level;
    static LiquidMode liquid;
#if SCREENSAVER_TEST
    static ScreensaverTestMode screensaver_test;
    Mode *const modes[] = {&screensaver_test};
#else
    Mode *const modes[] = {&gravity, &dice, &backgammon, &yesno, &snake,
                           &lamp, &level, &liquid};
#endif
    const uint8_t mode_count = sizeof(modes) / sizeof(modes[0]);

    uint8_t mode = 0;
    if (!settings_load_mode(&mode) || mode >= mode_count) mode = 0;
    ESP_LOGI(TAG, "старт в режиме %s", modes[mode]->name());

    bool mode_entered = false;
    bool save_pending = false;
    uint32_t last_switch_ms = 0;

    float brightness = BRIGHT_ACTIVE;
    Quat q_prev = {1, 0, 0, 0};
    bool have_prev = false;
    int linacc_hits = 0;

    while (true) {
        uint32_t now = now_ms();

        // ---- Кнопка (долгое нажатие выключает куб внутри power_poll_button)
        if (power_poll_button() == BTN_SHORT && !(mode_entered && modes[mode]->on_button())) {
            mode = (mode + 1) % mode_count;
            mode_entered = false;
            save_pending = true;
            last_switch_ms = now;
            ESP_LOGI(TAG, "режим %s", modes[mode]->name());
        }
        if (save_pending && now - last_switch_ms > SETTINGS_SAVE_DELAY_MS) {
            settings_save_mode(mode);
            save_pending = false;
        }

        // ---- IMU
        ImuSample s;
        if (!imu_read(&s)) {
            vTaskDelay(1);
            continue;
        }

        // Скорость поворота (q и -q — одна ориентация, поэтому выравниваем знак)
        if (!have_prev) { q_prev = s.q; have_prev = true; }
        if (quat_dot(q_prev, s.q) < 0) q_prev = {-q_prev.w, -q_prev.x, -q_prev.y, -q_prev.z};
        float motion = (fabsf(s.q.w - q_prev.w) + fabsf(s.q.x - q_prev.x) +
                        fabsf(s.q.y - q_prev.y) + fabsf(s.q.z - q_prev.z)) * 1000.0f;
        q_prev = s.q;

        // Тряска: резкий поворот или несколько кадров сильного линейного ускорения
        if (s.lin_acc_g > SHAKE_LINACC_G) linacc_hits += 2;
        else if (linacc_hits > 0) linacc_hits--;
        bool shake = motion > SHAKE_THRESHOLD || linacc_hits >= 2 * SHAKE_LINACC_HITS;
        if (shake) linacc_hits = 0;

        Frame frame = {now, s.q, rotate_vector({0, 0, 1}, quat_conj(s.q)), s.lin_acc, motion, shake};
        static bool up_logged = false;
        if (!up_logged && now > 3000) {     // для проверки раскладки: какая грань сверху
            up_logged = true;
            ESP_LOGI(TAG, "вверх: %.2f %.2f %.2f, грань сверху: %d", frame.up.x, frame.up.y, frame.up.z,
                     face_up(frame.up, 0.7f));
        }
        RenderParams rp;

        // ---- Режим
        if (!mode_entered) {
            modes[mode]->enter(frame);
            mode_entered = true;
        }
        modes[mode]->update(frame, rp);

        // ---- Рендер
        if (rp.ramp) {
            if (brightness < rp.brightness) brightness = fminf(brightness + BRIGHT_RAMP_STEP, rp.brightness);
            if (brightness > rp.brightness) brightness = fmaxf(brightness - BRIGHT_RAMP_STEP, rp.brightness);
        } else {
            brightness = rp.brightness;
        }
        leds_render(brightness, rp.snap);
        vTaskDelay(pdMS_TO_TICKS(FRAME_DELAY_MS));
    }
}

extern "C" void app_main(void) {
    power_hold_on();
    settings_init();
    button_init();
    leds_init();
#if LED_MAP_TEST
    button_start_task();
    led_map_test_start();
    return;
#endif
    geometry_init();
    button_start_task();
    xTaskCreate(task_cube, "cube", 8192, NULL, 5, NULL);
}
