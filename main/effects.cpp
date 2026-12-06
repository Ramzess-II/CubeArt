#include "effects.h"

#include <math.h>
#include <string.h>
#include "cube_math.h"
#include "esp_random.h"
#include "geometry.h"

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

float frand() { return (esp_random() % 10000) / 10000.0f; }

float clamp01(float v) { return v < 0 ? 0 : (v > 1 ? 1 : v); }

Color scale_color(Color c, float k) { return {(uint8_t)(c.r * k), (uint8_t)(c.g * k), (uint8_t)(c.b * k)}; }

} // namespace

// ------------------------------------------------------------------ Огонь ----
// Жар рождается в самом низу и поднимается вверх, остывая по пути: языки пламени
// бегут снизу вверх, нижний ряд тоже мерцает. Пламя горит вверх, как бы куб ни лежал.
void IdleEffects::fire_step(Vec3 up) {
    float next[TOTAL_LEDS];
    for (int p = 0; p < TOTAL_LEDS; p++) {
        float h = vec_dot(pixel_position(p), up);
        int nb[8];
        int n = pixel_neighbors(p, nb);
        float sum = 0;
        int below = 0;
        for (int k = 0; k < n; k++) {
            if (vec_dot(pixel_position(nb[k]), up) < h - 0.3f) { sum += heat_[nb[k]]; below++; }
        }
        float src;
        if (below == 0) {
            // самый низ: очаг то вспыхивает, то проседает
            src = frand() < 0.25f ? 0.25f + 0.3f * frand() : 0.6f + 0.4f * frand();
        } else {
            src = sum / below * (0.45f + 0.40f * frand());   // остывает по пути вверх
        }
        next[p] = heat_[p] * 0.25f + src * 0.75f;
    }
    for (int p = 0; p < TOTAL_LEDS; p++) {
        heat_[p] = next[p];
        float t = heat_[p];
        target_leds[p] = {
            (uint8_t)(255 * clamp01(t * 2.0f)),
            (uint8_t)(170 * clamp01(t * 2.6f - 0.8f)),
            (uint8_t)(60 * clamp01(t * 3.0f - 2.2f)),
        };
    }
}

// ----------------------------------------------------------------- Радуга ----
// Радуга вращается вокруг вертикали
void IdleEffects::rainbow_step(uint32_t now_ms, Vec3 up) {
    Vec3 ref = fabsf(up.x) < 0.9f ? Vec3{1, 0, 0} : Vec3{0, 1, 0};
    Vec3 e1 = {up.y * ref.z - up.z * ref.y, up.z * ref.x - up.x * ref.z, up.x * ref.y - up.y * ref.x};
    float len = sqrtf(vec_dot(e1, e1));
    e1 = {e1.x / len, e1.y / len, e1.z / len};
    Vec3 e2 = {up.y * e1.z - up.z * e1.y, up.z * e1.x - up.x * e1.z, up.x * e1.y - up.y * e1.x};
    float shift = (now_ms % 6000) * 360.0f / 6000.0f;
    for (int p = 0; p < TOTAL_LEDS; p++) {
        Vec3 pos = pixel_position(p);
        float angle = atan2f(vec_dot(pos, e2), vec_dot(pos, e1)) * 180.0f / (float)M_PI;
        float hue = angle + vec_dot(pos, up) * 30.0f + shift;
        target_leds[p] = hsv2rgb((uint16_t)(hue + 720.0f) % 360, 100, 100);
    }
}

// ------------------------------------------------------- «Жизнь» Конвея -----
void IdleEffects::life_seed() {
    for (int p = 0; p < TOTAL_LEDS; p++) life_age_[p] = (esp_random() % 100) < 35 ? 1 : 0;
    life_generation_ = 0;
}

void IdleEffects::life_step() {
    uint8_t next[TOTAL_LEDS];
    int alive = 0;
    bool changed = false;
    for (int p = 0; p < TOTAL_LEDS; p++) {
        int nb[8];
        int count = pixel_neighbors(p, nb);
        int n = 0;
        for (int i = 0; i < count; i++) if (life_age_[nb[i]]) n++;
        bool live = life_age_[p] ? (n == 2 || n == 3) : (n == 3);
        next[p] = live ? (uint8_t)(life_age_[p] < 250 ? life_age_[p] + 1 : 250) : 0;
        if ((next[p] != 0) != (life_age_[p] != 0)) changed = true;
        if (live) alive++;
    }
    memcpy(life_age_, next, sizeof(next));
    if (alive == 0 || !changed || ++life_generation_ > 80) life_seed();

    for (int p = 0; p < TOTAL_LEDS; p++) {
        uint8_t age = life_age_[p];
        if (!age) target_leds[p] = BLACK;
        else if (age == 1) target_leds[p] = {180, 255, 255};   // новорождённая
        else if (age < 5) target_leds[p] = {0, 160, 255};
        else target_leds[p] = {150, 0, 255};                    // долгожитель
    }
}

// ----------------------------------------------------------------- Дождь ----
// Капли появляются на самом верху и не спеша стекают вниз по настоящей гравитации,
// через рёбра. Голова капли — самая яркая, хвост тянется выше неё и гаснет.
void IdleEffects::rain_step(Vec3 up) {
    for (int i = 0; i < TOTAL_LEDS; i++) target_leds[i] = scale_color(target_leds[i], 0.72f);

    float top = -10;
    for (int p = 0; p < TOTAL_LEDS; p++) top = fmaxf(top, vec_dot(pixel_position(p), up));

    for (int i = 0; i < MAX_DROPS; i++) {
        int p = drops_[i];
        if (p < 0) {
            if (frand() < 0.12f) {            // новая капля в одной из самых верхних точек
                for (int tries = 0; tries < 20; tries++) {
                    int c = esp_random() % TOTAL_LEDS;
                    if (vec_dot(pixel_position(c), up) > top - 0.6f) { drops_[i] = c; break; }
                }
                if (drops_[i] >= 0) target_leds[drops_[i]] = {40, 110, 255};
            }
            continue;
        }
        // шаг к самому низкому соседу (с небольшим случайным разбросом)
        int nb[8];
        int n = pixel_neighbors(p, nb);
        float h = vec_dot(pixel_position(p), up);
        int next = -1;
        float best_h = h - 0.3f;              // только вниз
        for (int k = 0; k < n; k++) {
            float hk = vec_dot(pixel_position(nb[k]), up) + (frand() - 0.5f) * 0.2f;
            if (hk < best_h) { best_h = hk; next = nb[k]; }
        }
        drops_[i] = next;                     // дно — капля просто исчезает
        if (next >= 0) target_leds[next] = {40, 110, 255};
    }
}

// ------------------------------------------------------------- Светлячки ----
// Несколько светлячков бродят по поверхности и мерцают
void IdleEffects::fireflies_step() {
    for (int i = 0; i < TOTAL_LEDS; i++) target_leds[i] = scale_color(target_leds[i], 0.7f);
    for (int i = 0; i < FIREFLIES; i++) {
        if (frand() < 0.3f) {                 // иногда сворачивают
            const IVec all[6] = {{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}};
            IVec d;
            do { d = all[esp_random() % 6]; } while (d == fly_pos_[i].n || d == -fly_pos_[i].n);
            fly_dir_[i] = d;
        }
        if (frand() < 0.6f) sticker_step(&fly_pos_[i], &fly_dir_[i]);
        fly_phase_[i] += 0.25f + 0.2f * frand();
        float glow = 0.35f + 0.65f * (0.5f + 0.5f * sinf(fly_phase_[i]));
        int p = sticker_pixel(fly_pos_[i]);
        if (p >= 0) target_leds[p] = scale_color({255, 180, 0}, glow);
    }
}

// ------------------------------------------------------- Северное сияние ----
// Переливающиеся зелёно-бирюзово-фиолетовые волны, наверху ярче
void IdleEffects::aurora_step(uint32_t now_ms, Vec3 up) {
    float t = now_ms / 1000.0f;
    for (int p = 0; p < TOTAL_LEDS; p++) {
        Vec3 q = pixel_position(p);
        float h = (vec_dot(q, up) + 1.5f) / 3.0f;
        float w1 = sinf(q.x * 1.3f + t * 0.7f) + sinf(q.y * 1.1f - t * 0.5f) + sinf(q.z * 0.9f + t * 0.3f);
        float w2 = sinf((q.x + q.y) * 0.8f + t * 0.4f + w1);
        float bright = clamp01(0.25f + 0.75f * (0.5f + 0.5f * w2)) * (0.3f + 0.7f * h);
        float hue = 120.0f + 80.0f * (0.5f + 0.5f * sinf(w1 + t * 0.2f)) + 80.0f * h;  // зелёный → фиолетовый
        target_leds[p] = scale_color(hsv2rgb((uint16_t)hue % 360, 100, 100), bright);
    }
}

// -------------------------------------------------------- Звёздное небо -----
// Тёмно-синее небо, мерцающие звёзды и изредка падающая звезда через грани
void IdleEffects::stars_step() {
    for (int p = 0; p < TOTAL_LEDS; p++) {
        if (frand() < 0.02f) star_target_[p] = frand() < 0.3f ? 0.4f + 0.6f * frand() : 0.0f;
        star_[p] += (star_target_[p] - star_[p]) * 0.08f;
        // Фиолетовое небо и фиолетовые звёзды. Фон заметно ярче, чем кажется:
        // после гаммы и на яркости заставки тёмные значения иначе гаснут в ноль.
        float k = star_[p];
        target_leds[p] = {(uint8_t)(55 + 145 * k), (uint8_t)(70 * k), (uint8_t)(105 + 150 * k)};
    }
    if (meteor_left_ <= 0 && frand() < 0.004f) {
        meteor_ = pixel_sticker(esp_random() % TOTAL_LEDS);
        const IVec all[6] = {{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}};
        do { meteor_dir_ = all[esp_random() % 6]; } while (meteor_dir_ == meteor_.n || meteor_dir_ == -meteor_.n);
        meteor_left_ = 7;
    }
    if (meteor_left_ > 0) {
        Sticker trail = meteor_;
        sticker_step(&meteor_, &meteor_dir_);
        meteor_left_--;
        int head = sticker_pixel(meteor_), tail = sticker_pixel(trail);
        if (tail >= 0) target_leds[tail] = {170, 40, 255};
        if (head >= 0) target_leds[head] = {240, 170, 255};
    }
}

const char *idle_effect_name(IdleEffect e) {
    static const char *const NAMES[IDLE_EFFECT_COUNT] = {
        "Рубик", "Матрица", "Искры", "Дыхание", "Огонь", "Радуга",
        "Жизнь", "Дождь", "Светлячки", "Северное сияние", "Звёздное небо",
    };
    return e < IDLE_EFFECT_COUNT ? NAMES[e] : "?";
}

void IdleEffects::start(IdleEffect effect, uint32_t now_ms, bool fresh) {
    effect_ = effect;
    last_step_ms_ = now_ms;
    breath_cycle_ = now_ms / BREATH_PERIOD_MS;
    breath_hue_ = esp_random() % 360;
    if (effect == IDLE_FIRE) memset(heat_, 0, sizeof(heat_));
    if (effect == IDLE_LIFE) life_seed();
    if (effect == IDLE_RAIN) for (auto &d : drops_) d = -1;
    if (effect == IDLE_FIREFLIES) {
        for (int i = 0; i < FIREFLIES; i++) {
            fly_pos_[i] = pixel_sticker(esp_random() % TOTAL_LEDS);
            IVec col, row;
            face_axes(face_of_normal(fly_pos_[i].n), &col, &row);
            fly_dir_[i] = (i % 2) ? col : row;
            fly_phase_[i] = frand() * 6.28f;
        }
    }
    if (effect == IDLE_STARS) {
        for (int p = 0; p < TOTAL_LEDS; p++) star_[p] = star_target_[p] = 0;
        meteor_left_ = 0;
    }
    if (effect == IDLE_RAIN || effect == IDLE_FIREFLIES) fill_all_faces(BLACK);
    if (!fresh) return;
    if (effect == IDLE_RUBIK) {
        for (int f = 0; f < FACES_COUNT; f++) fill_face_solid(f, PALETTE[f]);
    } else if (effect == IDLE_MATRIX || effect == IDLE_SPARKLE) {
        fill_all_faces(BLACK);
    }
}

void IdleEffects::step(uint32_t now_ms, Vec3 up) {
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
    case IDLE_FIRE:
        if (elapsed > 60) { fire_step(up); last_step_ms_ = now_ms; }
        break;
    case IDLE_RAINBOW:
        rainbow_step(now_ms, up);
        break;
    case IDLE_LIFE:
        if (elapsed > 450) { life_step(); last_step_ms_ = now_ms; }
        break;
    case IDLE_RAIN:
        if (elapsed > 150) { rain_step(up); last_step_ms_ = now_ms; }
        break;
    case IDLE_FIREFLIES:
        if (elapsed > 120) { fireflies_step(); last_step_ms_ = now_ms; }
        break;
    case IDLE_AURORA:
        aurora_step(now_ms, up);
        break;
    case IDLE_STARS:
        if (elapsed > 60) { stars_step(); last_step_ms_ = now_ms; }
        break;
    default: {
        // Дыхание: плавная волна (1 − cos) — без излома внизу; цвет меняется,
        // когда куб почти погас, поэтому смены не видно
        uint32_t cycle = now_ms / BREATH_PERIOD_MS;
        if (cycle != breath_cycle_) {
            breath_cycle_ = cycle;
            breath_hue_ = (breath_hue_ + 60 + esp_random() % 180) % 360;
        }
        float phase = (float)(now_ms % BREATH_PERIOD_MS) / BREATH_PERIOD_MS;
        float wave = 0.5f - 0.5f * cosf(phase * 2.0f * (float)M_PI);   // 0 → 1 → 0
        float level = 0.03f + 0.97f * wave * wave * (3.0f - 2.0f * wave);  // мягче у краёв
        fill_all_faces(hsv2rgb(breath_hue_, 100, (uint8_t)(level * 100)));
        break;
    }
    }
}

float IdleEffects::brightness() const {
    switch (effect_) {
    case IDLE_FIRE:
    case IDLE_LIFE:
    case IDLE_RAIN:
    case IDLE_FIREFLIES:
    case IDLE_AURORA:
    case IDLE_STARS:
        return BRIGHT_IDLE_AMBIENT;
    default:
        return BRIGHT_IDLE;
    }
}
