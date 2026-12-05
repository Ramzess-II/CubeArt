#pragma once
#include "button.h"

// Удержание питания включено сразу после старта
void power_hold_on();
// Красная вспышка и отключение питания. Не возвращается.
[[noreturn]] void power_shutdown();
// Забрать событие кнопки. Долгое нажатие сразу выключает куб.
ButtonEvent power_poll_button();
