#pragma once
#include <stdint.h>
#include "leds.h"

// Цвета мировых направлений (режим «Гравитация» и заставки)
extern const Color PALETTE[FACES_COUNT];   // вверх, вниз, вперёд, назад, вправо, влево

enum IdleEffect : uint8_t {
    IDLE_RUBIK = 0,
    IDLE_MATRIX,
    IDLE_SPARKLE,
    IDLE_BREATH,
    IDLE_EFFECT_COUNT,
};

// Заставки при бездействии. Рисуют в target_leds.
class IdleEffects {
public:
    // fresh = true: начать с чистого кадра (для «Рубика» — с собранного куба)
    void start(IdleEffect effect, uint32_t now_ms, bool fresh);
    void step(uint32_t now_ms);
    IdleEffect current() const { return effect_; }

private:
    IdleEffect effect_ = IDLE_RUBIK;
    uint32_t last_step_ms_ = 0;
    uint32_t breath_cycle_ = 0;
    uint16_t breath_hue_ = 0;
};
