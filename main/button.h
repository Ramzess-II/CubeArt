#pragma once
#include <stdint.h>

enum ButtonEvent : uint8_t {
    BTN_NONE = 0,
    BTN_SHORT,      // короткое нажатие — следующий режим
    BTN_LONG,       // удержание — выключение
};

void button_init();
bool button_is_pressed();
// Запустить задачу опроса. Она ждёт, пока отпустят кнопку, которой куб включили.
void button_start_task();
// Забрать следующее событие (без ожидания)
ButtonEvent button_get_event();
