#include "modes.h"

#include <math.h>
#include "esp_random.h"

static Color scale_c(Color c, float k) {
    if (k < 0) k = 0;
    if (k > 1) k = 1;
    return {(uint8_t)(c.r * k), (uint8_t)(c.g * k), (uint8_t)(c.b * k)};
}

// ================================================================== Лампа ====

static const uint8_t LAMP_BRIGHT[FACES_COUNT] = LAMP_LEVELS;

static Color lamp_color(float hue) {
    if (hue >= 360.0f) return {255, 150, 60};   // тёплый белый (ночник)
    return hsv2rgb((uint16_t)hue, 100, 100);
}

void LampMode::enter(const Frame &f) {
    if (!settings_load_lamp(&lamp_) || lamp_.hue >= 420 || lamp_.level >= FACES_COUNT) lamp_ = {380, 2};
    hue_ = lamp_.hue;
    q_prev_ = f.q;
    tracker_.reset();
    dirty_ = false;
}

void LampMode::update(const Frame &f, RenderParams &out) {
    uint32_t now = f.now_ms;

    // Поворот вокруг вертикали: dq = q · q_prev⁻¹ в мировых осях, угол вокруг Z ≈ 2·dq.z
    Quat dq = quat_mul(f.q, quat_conj(q_prev_));
    if (dq.w < 0) dq = {-dq.w, -dq.x, -dq.y, -dq.z};
    q_prev_ = f.q;
    float yaw = 2.0f * dq.z;
    if (fabsf(yaw) > LAMP_HUE_DEADBAND) {
        hue_ += yaw * 180.0f / (float)M_PI;     // полный оборот = весь круг цветов
        while (hue_ < 0) hue_ += 420.0f;
        while (hue_ >= 420.0f) hue_ -= 420.0f;
        dirty_ = true;
        changed_ms_ = now;
    }

    // Яркость: какой гранью вверх лежит лампа
    if (tracker_.update(f.up, now) && tracker_.stable() >= 0) {
        uint8_t level = tracker_.stable();
        if (level != lamp_.level) {
            lamp_.level = level;
            level_shown_until_ms_ = now + 1200;
            dirty_ = true;
            changed_ms_ = now;
        }
    }

    if (dirty_ && now - changed_ms_ > SETTINGS_SAVE_DELAY_MS) {
        lamp_.hue = (uint16_t)hue_;
        settings_save_lamp(lamp_);
        dirty_ = false;
    }

    Color c = lamp_color(hue_);
    if ((int32_t)(level_shown_until_ms_ - now) > 0) draw_digit_all_faces(lamp_.level + 1, c);
    else fill_all_faces(c);
    out.brightness = LAMP_BRIGHT[lamp_.level];
    out.ramp = true;
}

// ================================================================ Уровень ====

void LevelMode::enter(const Frame &f) { down_ = {-f.up.x, -f.up.y, -f.up.z}; }

void LevelMode::update(const Frame &f, RenderParams &out) {
    out.brightness = BRIGHT_ACTIVE;
    out.snap = true;

    // Шарик катится с небольшой инерцией
    Vec3 target = {-f.up.x, -f.up.y, -f.up.z};
    down_ = vec_normalized({down_.x + (target.x - down_.x) * 0.12f,
                            down_.y + (target.y - down_.y) * 0.12f,
                            down_.z + (target.z - down_.z) * 0.12f});
    Vec3 up = {-down_.x, -down_.y, -down_.z};

    // Фон: грань, выставленная в горизонт (< 2°), зелёная, почти (< 5°) — жёлтая
    int level_face = face_up(f.up, 0.99939f);
    int near_face = face_up(f.up, 0.99619f);

    for (int p = 0; p < TOTAL_LEDS; p++) {
        int face = p / LEDS_PER_FACE;
        Vec3 dir = vec_normalized(pixel_position(p));
        float ball = expf(-(1.0f - vec_dot(dir, down_)) / 0.03f);
        float bubble = expf(-(1.0f - vec_dot(dir, up)) / 0.03f);

        float r = 0, g = 0, b = 25;
        if (face == level_face) { r = 0; g = 90; b = 0; }
        else if (face == near_face) { r = 70; g = 60; b = 0; }
        r += 255 * ball + 200 * bubble;
        g += 140 * ball + 255 * bubble;
        b += 0 * ball + 255 * bubble;
        target_leds[p] = {(uint8_t)fminf(r, 255), (uint8_t)fminf(g, 255), (uint8_t)fminf(b, 255)};
    }
}

// =============================================================== Жидкость ====

void LiquidMode::enter(const Frame &f) {
    surface_ = f.up;
    vel_ = {0, 0, 0};
}

void LiquidMode::update(const Frame &f, RenderParams &out) {
    out.brightness = BRIGHT_ACTIVE;
    out.snap = false;

    // Поверхность тянется к горизонту пружиной с затуханием; рывки её раскачивают
    const float K = 0.06f, DAMP = 0.10f, KICK = 0.08f;
    vel_.x += (f.up.x - surface_.x) * K - vel_.x * DAMP - f.lin_acc.x * KICK;
    vel_.y += (f.up.y - surface_.y) * K - vel_.y * DAMP - f.lin_acc.y * KICK;
    vel_.z += (f.up.z - surface_.z) * K - vel_.z * DAMP - f.lin_acc.z * KICK;
    surface_ = vec_normalized({surface_.x + vel_.x, surface_.y + vel_.y, surface_.z + vel_.z});

    float t = f.now_ms / 1000.0f;
    for (int p = 0; p < TOTAL_LEDS; p++) {
        Vec3 pos = pixel_position(p);
        float wave = 0.08f * sinf(t * 3.0f + pos.x * 2.1f + pos.y * 1.3f + pos.z * 0.7f);
        float depth = -(vec_dot(pos, surface_) + wave);     // > 0 — под водой
        if (depth < 0) {
            target_leds[p] = BLACK;
        } else if (depth < 0.45f) {
            target_leds[p] = {40, 190, 255};                // поверхность
        } else {
            float k = 1.0f - fminf((depth - 0.45f) / 1.5f, 0.6f);
            target_leds[p] = scale_c({0, 50, 255}, k);
        }
    }
}
