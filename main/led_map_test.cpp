// ============================================================================
//  Тестовая прошивка «где какой светодиод» (LED_MAP_TEST = 1 в config.h).
//  Работает от батареи, без компьютера. Отмечать — программой tools/led_mapper.py.
//
//  Этап 1 «Порядок»: три белые вспышки, затем светодиоды 0…53 загораются по одному
//  раз в LED_MAP_STEP_MS. Цвет — номер девятки:
//    0–8 красный, 9–17 зелёный, 18–26 синий, 27–35 жёлтый, 36–44 розовый, 45–53 голубой.
//  Уже показанные остаются гореть тускло. После 53-го — пауза и всё сначала.
//
//  Этап 2 «Ориентация» (короткое нажатие кнопки): весь куб светится цветом той
//  оси датчика, что смотрит вверх:
//    +X красный, −X голубой, +Y зелёный, −Y розовый, +Z синий, −Z жёлтый.
//  Ещё одно нажатие — снова этап 1 с начала. Долгое нажатие — выключение.
// ============================================================================
#include "led_map_test.h"

#include <stdlib.h>
#include "button.h"
#include "config.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "imu.h"
#include "leds.h"
#include "power.h"

static const char *TAG = "ledmap";

static constexpr Color GROUP_COLORS[6] = {
    {255, 0, 0}, {0, 255, 0}, {0, 0, 255}, {255, 200, 0}, {255, 0, 160}, {0, 220, 255},
};
// Порядок: +X, −X, +Y, −Y, +Z, −Z
static constexpr Color AXIS_COLORS[6] = {
    {255, 0, 0}, {0, 220, 255}, {0, 255, 0}, {255, 0, 160}, {0, 0, 255}, {255, 200, 0},
};

static uint32_t now_ms() { return xTaskGetTickCount() * portTICK_PERIOD_MS; }

static Color dim(Color c) { return {(uint8_t)(c.r / 6), (uint8_t)(c.g / 6), (uint8_t)(c.b / 6)}; }

static void start_flashes() {
    for (int i = 0; i < 3; i++) {
        fill_all_faces({120, 120, 120});
        leds_show_now(BRIGHT_SERVICE);
        vTaskDelay(pdMS_TO_TICKS(250));
        fill_all_faces(BLACK);
        leds_show_now(BRIGHT_SERVICE);
        vTaskDelay(pdMS_TO_TICKS(400));
    }
    vTaskDelay(pdMS_TO_TICKS(600));
}

static void task_led_map(void *) {
    bool imu_ok = imu_hw_init();
    if (imu_ok) imu_prepare_raw();

    bool orientation = false;
    bool restart = true;
    int led = 0;
    uint32_t last_step = 0;

    while (true) {
        if (power_poll_button() == BTN_SHORT) {
            orientation = !orientation;
            restart = !orientation;
            ESP_LOGI(TAG, "этап «%s»", orientation ? "Ориентация" : "Порядок");
        }

        if (orientation) {
            Color c = {25, 25, 25};             // куб стоит не на грани / нет датчика
            if (imu_ok) {
                int16_t a[3], g[3];
                imu_read_raw(a, g);
                int axis = 0;
                for (int i = 1; i < 3; i++) if (abs(a[i]) > abs(a[axis])) axis = i;
                if (abs(a[axis]) > 11500) c = AXIS_COLORS[axis * 2 + (a[axis] > 0 ? 0 : 1)];  // ~0.7g
            }
            fill_all_faces(c);
            leds_show_now(BRIGHT_SERVICE);
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        if (restart) {
            start_flashes();
            fill_all_faces(BLACK);
            led = 0;
            last_step = now_ms();
            restart = false;
            target_leds[0] = GROUP_COLORS[0];
            leds_show_now(BRIGHT_SERVICE);
            ESP_LOGI(TAG, "LED 0");
        }

        if (now_ms() - last_step >= LED_MAP_STEP_MS) {
            last_step = now_ms();
            target_leds[led] = dim(GROUP_COLORS[led / LEDS_PER_FACE]);
            if (++led >= TOTAL_LEDS) {
                leds_show_now(BRIGHT_SERVICE);
                vTaskDelay(pdMS_TO_TICKS(3000));    // полюбоваться на итог
                restart = true;
                continue;
            }
            target_leds[led] = GROUP_COLORS[led / LEDS_PER_FACE];
            leds_show_now(BRIGHT_SERVICE);
            ESP_LOGI(TAG, "LED %d", led);
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

void led_map_test_start() { xTaskCreate(task_led_map, "ledmap", 4096, NULL, 5, NULL); }
