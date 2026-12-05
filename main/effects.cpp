#include "effects.h"

#include <math.h>
#include "cube_math.h"
#include "esp_random.h"

const Color PALETTE[FACES_COUNT] = {
    {255, 0, 0},     // вверх    — красный
    {0, 0, 255},     // вниз     — синий
    {0, 255, 0},     // вперёд   — зелёный
    {255, 255, 0},   // назад    — жёлтый
    {255, 0, 255},   // вправо   — пурпурный
    {0, 255, 151},   // влево    — бирюзовый (151 с гаммой = прежние 80 без неё)
};

namespace {

// ---------------------------------------------------------------- Рубик -----
void cycle_4_pixels(int i1, int i2, int i3, int i4) {
    Color temp = target_leds[i4];
    target_leds[i4] = target_leds[i3];
    target_leds[i3] = target_leds[i2];
    target_leds[i2] = target_leds[i1];
    target_leds[i1] = temp;
}

void rotate_face_itself(int face) {
    int s = face * LEDS_PER_FACE;
    cycle_4_pixels(s + 0, s + 2, s + 8, s + 6);
    cycle_4_pixels(s + 1, s + 5, s + 7, s + 3);
}

void rubik_step() {
    const int U = 0 * 9, D = 1 * 9, F = 2 * 9, B = 3 * 9, R = 4 * 9, L = 5 * 9;
    switch (esp_random() % 4) {
    case 0:
        rotate_face_itself(4);
        cycle_4_pixels(F + 2, U + 2, B + 6, D + 2);
        cycle_4_pixels(F + 5, U + 5, B + 3, D + 5);
        cycle_4_pixels(F + 8, U + 8, B + 0, D + 8);
        break;
    case 1:
        rotate_face_itself(5);
        cycle_4_pixels(F + 0, D + 0, B + 8, U + 0);
        cycle_4_pixels(F + 3, D + 3, B + 5, U + 3);
        cycle_4_pixels(F + 6, D + 6, B + 2, U + 6);
        break;
    case 2:
        rotate_face_itself(0);
        cycle_4_pixels(F + 0, L + 0, B + 0, R + 0);
        cycle_4_pixels(F + 1, L + 1, B + 1, R + 1);
        cycle_4_pixels(F + 2, L + 2, B + 2, R + 2);
        break;
    default:
        rotate_face_itself(1);
        cycle_4_pixels(F + 6, R + 6, B + 6, L + 6);
        cycle_4_pixels(F + 7, R + 7, B + 7, L + 7);
        cycle_4_pixels(F + 8, R + 8, B + 8, L + 8);
        break;
    }
}

// --------------------------------------------------------------- Матрица ----
void matrix_step() {
    for (int f = 0; f < FACES_COUNT; f++) {
        int s = f * LEDS_PER_FACE;
        for (int col = 0; col < 3; col++) {
            target_leds[s + col + 6] = target_leds[s + col + 3];
            target_leds[s + col + 3] = target_leds[s + col];
            if ((esp_random() % 100) < 40) {
                float level = ((esp_random() % 200) + 55) / 255.0f;   // как раньше, но с учётом гаммы
                target_leds[s + col] = {0, gamma_encode(level), 0};
            } else {
                target_leds[s + col] = BLACK;
            }
        }
    }
}

// ----------------------------------------------------------------- Искры ----
void sparkle_step() {
    const float fade = 0.90f;   // ≈ прежние 0.80 в линейной яркости
    for (int i = 0; i < TOTAL_LEDS; i++) {
        target_leds[i].r = (uint8_t)(target_leds[i].r * fade);
        target_leds[i].g = (uint8_t)(target_leds[i].g * fade);
        target_leds[i].b = (uint8_t)(target_leds[i].b * fade);
    }
    int spawns = (esp_random() % 2) + 1;
    for (int k = 0; k < spawns; k++) {
        target_leds[esp_random() % TOTAL_LEDS] = PALETTE[esp_random() % FACES_COUNT];
    }
}

} // namespace

void IdleEffects::start(IdleEffect effect, uint32_t now_ms, bool fresh) {
    effect_ = effect;
    last_step_ms_ = now_ms;
    breath_cycle_ = now_ms / BREATH_PERIOD_MS;
    breath_hue_ = esp_random() % 360;
    if (!fresh) return;
    if (effect == IDLE_RUBIK) {
        for (int f = 0; f < FACES_COUNT; f++) fill_face_solid(f, PALETTE[f]);
    } else if (effect == IDLE_MATRIX || effect == IDLE_SPARKLE) {
        fill_all_faces(BLACK);
    }
}

void IdleEffects::step(uint32_t now_ms) {
    uint32_t elapsed = now_ms - last_step_ms_;
    switch (effect_) {
    case IDLE_RUBIK:
        if (elapsed > SCRAMBLE_SPEED_MS) { rubik_step(); last_step_ms_ = now_ms; }
        break;
    case IDLE_MATRIX:
        if (elapsed > MATRIX_SPEED_MS) { matrix_step(); last_step_ms_ = now_ms; }
        break;
    case IDLE_SPARKLE:
        if (elapsed > SPARKLE_SPEED_MS) { sparkle_step(); last_step_ms_ = now_ms; }
        break;
    default: {
        // Дыхание: полсинусоиды за период, в начале каждого вдоха новый цвет
        uint32_t cycle = now_ms / BREATH_PERIOD_MS;
        if (cycle != breath_cycle_) {
            breath_cycle_ = cycle;
            breath_hue_ = esp_random() % 360;
        }
        float phase = (float)(now_ms % BREATH_PERIOD_MS) / BREATH_PERIOD_MS * (float)M_PI;
        float level = 0.05f + 0.95f * sinf(phase);
        fill_all_faces(hsv2rgb(breath_hue_, 100, (uint8_t)(level * 100)));
        break;
    }
    }
}
