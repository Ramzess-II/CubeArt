#include "button.h"

#include "config.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

static QueueHandle_t events;

void button_init() {
    gpio_config_t io = {};
    io.pin_bit_mask = 1ULL << BUTTON_PIN;
    io.mode = GPIO_MODE_INPUT;
    io.pull_up_en = GPIO_PULLUP_DISABLE;
    io.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&io);
    events = xQueueCreate(8, sizeof(ButtonEvent));
}

bool button_is_pressed() { return gpio_get_level(BUTTON_PIN) != 0; }

static void send(ButtonEvent e) { xQueueSend(events, &e, 0); }

static void task_button(void *) {
    // Кнопкой куб включают: ждём, пока её отпустят
    while (button_is_pressed()) vTaskDelay(pdMS_TO_TICKS(BUTTON_POLL_MS));

    bool pressed = false;
    bool long_sent = false;
    TickType_t press_tick = 0;

    while (true) {
        bool reading = button_is_pressed();
        TickType_t now = xTaskGetTickCount();
        uint32_t held_ms = (now - press_tick) * portTICK_PERIOD_MS;

        if (reading && !pressed) {
            pressed = true;
            long_sent = false;
            press_tick = now;
        } else if (!reading && pressed) {
            pressed = false;
            if (!long_sent && held_ms > BUTTON_DEBOUNCE_MS && held_ms < LONG_PRESS_MS) send(BTN_SHORT);
        } else if (reading && pressed && !long_sent && held_ms >= LONG_PRESS_MS) {
            long_sent = true;
            send(BTN_LONG);
        }
        vTaskDelay(pdMS_TO_TICKS(BUTTON_POLL_MS));
    }
}

void button_start_task() { xTaskCreate(task_button, "btn", 2048, NULL, 10, NULL); }

ButtonEvent button_get_event() {
    ButtonEvent e;
    return xQueueReceive(events, &e, 0) == pdTRUE ? e : BTN_NONE;
}
