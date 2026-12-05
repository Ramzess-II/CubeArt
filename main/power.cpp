#include "power.h"

#include "config.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "leds.h"

void power_hold_on() {
    gpio_reset_pin(KUBE_POWER_PIN);
    gpio_set_direction(KUBE_POWER_PIN, GPIO_MODE_OUTPUT);
    gpio_set_level(KUBE_POWER_PIN, 1);
}

// Вызывается только из задачи куба, поэтому с лентой никто не конкурирует
void power_shutdown() {
    fill_all_faces(RED);
    leds_show_now(200);
    vTaskDelay(pdMS_TO_TICKS(500));
    leds_off();
    gpio_set_level(KUBE_POWER_PIN, 0);
    // Пока кнопку держат, питание идёт через неё: просто ждём
    while (true) vTaskDelay(pdMS_TO_TICKS(1000));
}

ButtonEvent power_poll_button() {
    ButtonEvent e = button_get_event();
    if (e == BTN_LONG) power_shutdown();
    return e;
}
