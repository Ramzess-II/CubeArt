#pragma once
#include <stdint.h>
#include "cube_math.h"
#include "geometry.h"
#include "leds.h"

// Цвета мировых направлений (режим «Гравитация» и заставки)
extern const Color PALETTE[FACES_COUNT];   // вверх, вниз, вперёд, назад, вправо, влево

enum IdleEffect : uint8_t {
    IDLE_RUBIK = 0,
    IDLE_MATRIX,
    IDLE_SPARKLE,
    IDLE_BREATH,
    IDLE_FIRE,
    IDLE_RAINBOW,
    IDLE_LIFE,
    IDLE_RAIN,
    IDLE_FIREFLIES,
    IDLE_AURORA,
    IDLE_STARS,
    IDLE_EFFECT_COUNT,
};

const char *idle_effect_name(IdleEffect e);

// Заставки при бездействии. Рисуют в target_leds.
class IdleEffects {
public:
    // fresh = true: начать с чистого кадра (для «Рубика» — с собранного куба)
    void start(IdleEffect effect, uint32_t now_ms, bool fresh);
    void step(uint32_t now_ms, Vec3 up);
    IdleEffect current() const { return effect_; }
    // Яркость для текущей заставки (на совсем низкой яркости плавные градиенты пропадают)
    float brightness() const;

private:
    IdleEffect effect_ = IDLE_RUBIK;
    uint32_t last_step_ms_ = 0;
    uint32_t breath_cycle_ = 0;
    uint16_t breath_hue_ = 0;
    static constexpr int FIRE_PUFFS = 8;
    static constexpr int FIRE_SPARKS = 3;
    struct FirePuff { float phi, z, speed, power; bool alive; };
    FirePuff puffs_[FIRE_PUFFS] = {};   // огонь: выбросы жара, бегущие вверх
    FirePuff sparks_[FIRE_SPARKS] = {}; // искры
    uint8_t life_age_[TOTAL_LEDS] = {}; // «Жизнь»: 0 — мёртвая клетка, иначе возраст
    uint16_t life_generation_ = 0;

    static constexpr int MAX_DROPS = 10;
    static constexpr int FIREFLIES = 5;
    int8_t drops_[MAX_DROPS];           // дождь: пиксель капли или -1
    Sticker fly_pos_[FIREFLIES];        // светлячки
    IVec fly_dir_[FIREFLIES];
    float fly_phase_[FIREFLIES];
    uint8_t star_bright_[TOTAL_LEDS] = {};  // звёзды: яркость в сырых единицах ленты
    uint8_t star_state_[TOTAL_LEDS] = {};   // 0 — пусто, 1..3 — оттенок, | 0x80 — разгорается
    Sticker meteor_;                    // падающая звезда
    IVec meteor_dir_;
    int meteor_left_ = 0;
    uint8_t meteor_tick_ = 0;

    void fire_step(uint32_t now_ms, Vec3 up);
    void falling_step(Vec3 up, Color head, Color trail, float fade, float spawn, bool straight);
    void fireflies_step();
    void aurora_step(uint32_t now_ms, Vec3 up);
    void stars_step();
    void rainbow_step(uint32_t now_ms, Vec3 up);
    void life_seed();
    void life_step();
};
