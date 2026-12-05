#pragma once
// ============================================================================
//  Все настройки куба в одном месте
// ============================================================================
#include "driver/gpio.h"

// ---------------------------------------------------------------- Железо ----
#define LED_GPIO                8
#define LEDS_PER_FACE           9
#define FACES_COUNT             6
#define TOTAL_LEDS              (LEDS_PER_FACE * FACES_COUNT)

#define KUBE_POWER_PIN          GPIO_NUM_7      // удержание питания
#define BUTTON_PIN              GPIO_NUM_4      // активный уровень — высокий
#define PIN_SDA                 5
#define PIN_SCL                 6
#define I2C_FREQ_HZ             400000

// ---------------------------------------------------------------- Кнопка ----
#define BUTTON_POLL_MS          20
#define BUTTON_DEBOUNCE_MS      50
#define LONG_PRESS_MS           1500            // удержание = выключение
#define CALIB_HOLD_MS           4000            // удержание при включении = калибровка

// --------------------------------------------------------------- Яркость ----
// 0-255, линейный множитель поверх гамма-корректированного цвета
#define BRIGHT_ACTIVE           100
#define BRIGHT_IDLE             10
#define BRIGHT_DICE             120
#define BRIGHT_FLASHLIGHT       90
#define BRIGHT_SERVICE          40              // калибровка / ошибки
#define BRIGHT_RAMP_STEP        0.5f            // скорость смены яркости за кадр

#define LED_GAMMA               2.2f            // 1.0 = без гамма-коррекции
#define LED_SMOOTHING           0.15f           // плавность смены цвета за кадр

// ---------------------------------------------------------------- Тайминги ---
#define FRAME_DELAY_MS          10
#define MODE_INDICATOR_MS       700             // показ номера режима при переключении
#define SETTINGS_SAVE_DELAY_MS  3000            // запись режима в NVS после последнего переключения

// ------------------------------------------------------------- Гравитация ---
#define IDLE_TIMEOUT_MS         10000
#define IDLE_CHANGE_INTERVAL_MS (2 * 60 * 1000)
#define MOVE_THRESHOLD          4
#define INERTIA_FACTOR          0.08f
#define GRAVITY_DEADZONE_DEG    40.0f

// -------------------------------------------------------------- Заставки ----
#define SCRAMBLE_SPEED_MS       400
#define MATRIX_SPEED_MS         120
#define SPARKLE_SPEED_MS        50
#define BREATH_PERIOD_MS        1600            // один вдох-выдох

// ------------------------------------------------------- Кубик / Да-Нет -----
#define SHAKE_THRESHOLD         150             // по скорости вращения
#define SHAKE_LINACC_G          1.5f            // по линейному ускорению, g
#define SHAKE_LINACC_HITS       3               // сколько кадров подряд (примерно) выше порога

#define DICE_CHAOS_TIME_MS      2000
#define DICE_DEMO_ON_MS         250
#define DICE_DEMO_OFF_MS        150
#define DICE_CHAOS_SPEED_MS     80

#define YESNO_INTRO_TIME_MS     3000
#define YESNO_THINK_TIME_MS     2000
#define YESNO_THINK_BLINK_MS    50

// ------------------------------------------------------------- Калибровка ---
#define CALIB_STILL_TIME_MS     1500            // сколько куб должен лежать неподвижно
#define CALIB_STILL_GYRO_RAW    300             // размах гироскопа (±250°/с шкала), ~2.3°/с
#define CALIB_STILL_ACCEL_RAW   800             // размах акселерометра (±2g шкала), ~0.05g
#define CALIB_SAMPLES           200
#define CALIB_ITERATIONS        8
