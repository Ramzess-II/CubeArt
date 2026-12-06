#include "leds.h"

#include <math.h>
#include <string.h>
#include "esp_check.h"
#include "led_strip.h"

Color target_leds[TOTAL_LEDS];

namespace {

struct ColorF { float r, g, b; };

led_strip_handle_t strip;
ColorF current_leds[TOTAL_LEDS];   // в линейной яркости 0..1: так переходы плавные
float gamma_lut[256];   // 0..255 -> 0..1 (линейная яркость)

const uint8_t DICE_PATTERNS[7][LEDS_PER_FACE] = {
    {0,0,0, 0,0,0, 0,0,0},
    {0,0,0, 0,1,0, 0,0,0}, // 1
    {1,0,0, 0,0,0, 0,0,1}, // 2
    {1,0,0, 0,1,0, 0,0,1}, // 3
    {1,0,1, 0,0,0, 1,0,1}, // 4
    {1,0,1, 0,1,0, 1,0,1}, // 5
    {1,0,1, 1,0,1, 1,0,1}, // 6
};

inline uint8_t to_u8(float v) {
    if (v <= 0.0f) return 0;
    if (v >= 255.0f) return 255;
    return (uint8_t)(v + 0.5f);
}

ColorF dither_err[TOTAL_LEDS];     // накопленная дробная часть (временной дизеринг)

// На яркости заставок (10–25) у диода всего 10–25 ступенек: плавные затухания
// идут рывками, тёмные оттенки уезжают в другой цвет, а тусклое просто гаснет.
// Дробную часть копим и отдаём в следующих кадрах: глаз усредняет 3 и 4 в 3.5.
// Ниже одной ступеньки не дизерим — мигание 0/1 на 30–50 Гц уже заметно.
inline uint8_t dithered(float v, float *err) {
    if (v < 1.0f) {
        *err = 0;
        return v >= 0.5f ? 1 : 0;
    }
    v += *err;
    uint8_t out = to_u8(v);
    *err = v - out;
    if (*err > 0.5f) *err = 0.5f;
    if (*err < -0.5f) *err = -0.5f;
    return out;
}

void push_to_strip(float brightness) {
    for (int i = 0; i < TOTAL_LEDS; i++) {
        led_strip_set_pixel(strip, i,
                            dithered(current_leds[i].r * brightness, &dither_err[i].r),
                            dithered(current_leds[i].g * brightness, &dither_err[i].g),
                            dithered(current_leds[i].b * brightness, &dither_err[i].b));
    }
    led_strip_refresh(strip);
}

} // namespace

void leds_init() {
    for (int i = 0; i < 256; i++) gamma_lut[i] = powf(i / 255.0f, LED_GAMMA);

    led_strip_config_t s_cfg;
    memset(&s_cfg, 0, sizeof(s_cfg));
    s_cfg.strip_gpio_num = LED_GPIO;
    s_cfg.max_leds = TOTAL_LEDS;
    s_cfg.led_model = LED_MODEL_WS2812;
    s_cfg.color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB;

    led_strip_rmt_config_t r_cfg;
    memset(&r_cfg, 0, sizeof(r_cfg));
    r_cfg.resolution_hz = 10 * 1000 * 1000;

    ESP_ERROR_CHECK(led_strip_new_rmt_device(&s_cfg, &r_cfg, &strip));
    leds_off();
}

void leds_render(float brightness, bool snap) {
    // Сглаживаем в линейной яркости (после гаммы), иначе гаснущий цвет
    // проваливается быстрее, а загорающийся вспыхивает в конце
    float k = snap ? 1.0f : LED_SMOOTHING;
    for (int i = 0; i < TOTAL_LEDS; i++) {
        current_leds[i].r += (gamma_lut[target_leds[i].r] - current_leds[i].r) * k;
        current_leds[i].g += (gamma_lut[target_leds[i].g] - current_leds[i].g) * k;
        current_leds[i].b += (gamma_lut[target_leds[i].b] - current_leds[i].b) * k;
    }
    push_to_strip(brightness);
}

void leds_show_now(float brightness) { leds_render(brightness, true); }

void leds_off() {
    fill_all_faces(BLACK);
    memset(current_leds, 0, sizeof(current_leds));
    led_strip_clear(strip);
}

// ------------------------------------------------------------------ Рисование

void fill_all_faces(Color c) {
    for (int i = 0; i < TOTAL_LEDS; i++) target_leds[i] = c;
}

void fill_face_solid(int face, Color c) {
    for (int k = 0; k < LEDS_PER_FACE; k++) target_leds[face * LEDS_PER_FACE + k] = c;
}

void draw_digit_on_face(int face, int number, Color c) {
    if (number < 0 || number > 6) number = 0;
    const uint8_t *pat = DICE_PATTERNS[number];
    for (int k = 0; k < LEDS_PER_FACE; k++) {
        target_leds[face * LEDS_PER_FACE + k] = pat[k] ? c : BLACK;
    }
}

void draw_digit_range(int first_face, int last_face, int number, Color c) {
    for (int f = first_face; f <= last_face; f++) draw_digit_on_face(f, number, c);
}

void draw_digit_all_faces(int number, Color c) { draw_digit_range(0, FACES_COUNT - 1, number, c); }

// ----------------------------------------------------------------------- Цвет

Color hsv2rgb(uint16_t h, uint8_t s, uint8_t v) {
    h %= 360;
    uint8_t rgb_max = v * 2.55f;
    uint8_t rgb_min = rgb_max * (100 - s) / 100.0f;
    uint8_t i = h / 60;
    uint8_t diff = h % 60;
    uint8_t rgb_adj = (rgb_max - rgb_min) * diff / 60;
    uint8_t r = 0, g = 0, b = 0;
    switch (i) {
    case 0: r = rgb_max;           g = rgb_min + rgb_adj; b = rgb_min;           break;
    case 1: r = rgb_max - rgb_adj; g = rgb_max;           b = rgb_min;           break;
    case 2: r = rgb_min;           g = rgb_max;           b = rgb_min + rgb_adj; break;
    case 3: r = rgb_min;           g = rgb_max - rgb_adj; b = rgb_max;           break;
    case 4: r = rgb_min + rgb_adj; g = rgb_min;           b = rgb_max;           break;
    case 5: r = rgb_max;           g = rgb_min;           b = rgb_max - rgb_adj; break;
    }
    return {r, g, b};
}

float gamma_decode(float c) { return powf(c / 255.0f, LED_GAMMA); }

uint8_t gamma_encode(float linear) {
    if (linear <= 0.0f) return 0;
    return to_u8(255.0f * powf(linear, 1.0f / LED_GAMMA));
}
