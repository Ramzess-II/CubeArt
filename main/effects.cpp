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
// Настоящий поворот слоя кубика Рубика: каждая наклейка слоя поворачивается
// на 90° вокруг оси вместе со своим кубиком — по геометрии, а не по номерам.
IVec rot90(IVec v, int axis, bool cw) {
    switch (axis) {
    case 0: return cw ? IVec{v.x, (int8_t)-v.z, v.y} : IVec{v.x, v.z, (int8_t)-v.y};
    case 1: return cw ? IVec{v.z, v.y, (int8_t)-v.x} : IVec{(int8_t)-v.z, v.y, v.x};
    default: return cw ? IVec{(int8_t)-v.y, v.x, v.z} : IVec{v.y, (int8_t)-v.x, v.z};
    }
}

void rubik_step() {
    int axis = esp_random() % 3;
    int layer = (int)(esp_random() % 3) - 1;
    bool cw = esp_random() & 1;
    Color old[TOTAL_LEDS];
    memcpy(old, target_leds, sizeof(old));
    for (int p = 0; p < TOTAL_LEDS; p++) {
        Sticker s = pixel_sticker(p);
        int c = axis == 0 ? s.cell.x : (axis == 1 ? s.cell.y : s.cell.z);
        if (c != layer) continue;
        Sticker r = {rot90(s.cell, axis, cw), rot90(s.n, axis, cw)};
        int q = sticker_pixel(r);
        if (q >= 0) target_leds[q] = old[p];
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
// Языки пламени: высота огня по кругу (вокруг вертикали) — сумма волн, бегущих
// с разной скоростью, поэтому языки растут, опадают и переползают по граням.
// Снизу вверх убегают выбросы жара, изредка взлетает искра. Горит вверх,
// как бы куб ни лежал. Подобрано в симуляторе tools/effect_sim.py.
namespace {

Color fire_palette(float t) {
    t = clamp01(t);
    float g = clamp01(t * 2.2f - 0.75f);
    return {(uint8_t)(255 * clamp01(t * 2.4f)), (uint8_t)(235 * powf(g, 1.3f)),
            (uint8_t)(120 * clamp01(t * 3.0f - 2.3f))};
}

float angle_diff(float a, float b) {
    float d = a - b;
    while (d > (float)M_PI) d -= 2.0f * (float)M_PI;
    while (d < -(float)M_PI) d += 2.0f * (float)M_PI;
    return d;
}

} // namespace

void IdleEffects::fire_step(uint32_t now_ms, Vec3 up) {
    const float dt = 0.03f;
    float t = (now_ms % 600000) / 1000.0f;
    Vec3 e1, e2;
    vec_basis(up, &e1, &e2);

    if (frand() < 4.0f * dt) {
        for (auto &p : puffs_) {
            if (p.alive) continue;
            p = {frand() * 6.2832f - 3.1416f, 0.0f, 2.2f + 1.2f * frand(), 0.5f + 0.4f * frand(), true};
            break;
        }
    }
    if (frand() < 0.5f * dt) {
        for (auto &s : sparks_) {
            if (s.alive) continue;
            s = {frand() * 6.2832f - 3.1416f, 1.0f, 1.8f + 0.8f * frand(), 1.0f, true};
            break;
        }
    }
    for (auto &p : puffs_) if (p.alive && (p.z += p.speed * dt) > 4.2f) p.alive = false;
    for (auto &s : sparks_) if (s.alive && (s.z += s.speed * dt) > 4.0f) s.alive = false;

    for (int p = 0; p < TOTAL_LEDS; p++) {
        Vec3 pos = pixel_position(p);
        float h = vec_dot(pos, up);
        float x = vec_dot(pos, e1), y = vec_dot(pos, e2);
        float phi = atan2f(y, x);
        float z = h + 1.5f;                                 // 0 у пола … 3 на крышке
        if (h > 1.4f) z = 3.0f + (1.45f - sqrtf(x * x + y * y)) * 0.55f;   // центр крышки дальше от огня

        float flame = 1.55f + 0.45f * sinf(2 * phi + 1.7f * t) + 0.35f * sinf(3 * phi - 2.6f * t + 1)
                    + 0.25f * sinf(5 * phi + 4.3f * t + 2) + 0.15f * sinf(7 * t + phi);
        float heat = powf(clamp01(0.92f - z / fmaxf(flame, 0.4f)), 0.9f);
        heat *= 0.78f + 0.22f * sinf(9 * t + p * 1.7f) * sinf(5.3f * t + p * 0.9f);   // мерцание
        for (const auto &pf : puffs_) {
            if (!pf.alive) continue;
            float d = angle_diff(phi, pf.phi) / 0.5f, dz = (z - pf.z) / 0.6f;
            float e = d * d + dz * dz;
            if (e < 9) heat += pf.power * expf(-e) * clamp01(1.25f - pf.z / 3.6f);
        }
        Color c = fire_palette(heat);
        for (const auto &s : sparks_) {
            if (!s.alive) continue;
            float d = angle_diff(phi, s.phi) / 0.35f, dz = (z - s.z) / 0.35f;
            float e = d * d + dz * dz;
            if (e > 9) continue;
            float g = expf(-e);
            c = {(uint8_t)fminf(255, c.r + 255 * g), (uint8_t)fminf(255, c.g + 230 * g),
                 (uint8_t)fminf(255, c.b + 90 * g)};
        }
        target_leds[p] = c;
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
// Капли бегут вниз по поверхности, как бы куб ни лежал. Общий код для дождя и «Матрицы».
// straight — падать строго вниз (без бокового разброса), trail — цвет следа за головой.
void IdleEffects::falling_step(Vec3 up, Color head, Color trail, float fade, float spawn, bool straight) {
    for (int i = 0; i < TOTAL_LEDS; i++) target_leds[i] = scale_color(target_leds[i], fade);

    float top = -10;
    for (int p = 0; p < TOTAL_LEDS; p++) top = fmaxf(top, vec_dot(pixel_position(p), up));

    for (int i = 0; i < MAX_DROPS; i++) {
        int p = drops_[i];
        if (p < 0) {
            if (frand() < spawn) {            // новая капля в одной из самых верхних точек
                for (int tries = 0; tries < 20; tries++) {
                    int c = esp_random() % TOTAL_LEDS;
                    if (vec_dot(pixel_position(c), up) > top - 0.6f) { drops_[i] = c; break; }
                }
                if (drops_[i] >= 0) target_leds[drops_[i]] = head;
            }
            continue;
        }
        int nb[8];
        int n = pixel_neighbors(p, nb);
        Vec3 pp = pixel_position(p);
        float h = vec_dot(pp, up);
        int next = -1;
        float best = h - 0.3f;                // только вниз
        for (int k = 0; k < n; k++) {
            Vec3 q = pixel_position(nb[k]);
            float hk = vec_dot(q, up);
            if (hk >= h - 0.3f) continue;
            if (straight) {                   // при равной высоте — тот, что прямо под нами
                Vec3 d = {q.x - pp.x, q.y - pp.y, q.z - pp.z};
                float dh = vec_dot(d, up);
                hk += 0.15f * sqrtf(fmaxf(vec_dot(d, d) - dh * dh, 0));
            } else {
                hk += (frand() - 0.5f) * 0.2f;
            }
            if (hk < best) { best = hk; next = nb[k]; }
        }
        target_leds[p] = trail;
        drops_[i] = next;                     // дно — капля просто исчезает
        if (next >= 0) target_leds[next] = head;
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
// Звёздное небо как в сережках TetrisEarrings: чёрное небо, звёзды зажигаются
// редко, быстро разгораются и медленно гаснут. Оттенки — малиновый, синий,
// фиолетовый, без зелёного. Яркость задаётся в сырых единицах ленты (как там),
// поэтому у заставки своя общая яркость 255 — см. brightness().
static constexpr uint8_t STAR_RISING = 0x80, STAR_COLOR = 0x07;

static Color star_raw(uint8_t hue, int b) {
    // сырое значение ленты -> target_leds (в гамме), чтобы на выходе получилось ровно b
    auto enc = [](int v) { return gamma_encode(v / 255.0f); };
    if (hue == 1) return {enc(b), 0, enc(b / 6)};          // малиновый
    if (hue == 2) return {enc(b / 6), 0, enc(b)};          // синий
    return {enc(b / 2), 0, enc(b)};                        // фиолетовый
}

void IdleEffects::stars_step() {
    for (int p = 0; p < TOTAL_LEDS; p++) {
        uint8_t s = star_state_[p];
        if (s == 0) {
            if (esp_random() % 1000 < 3) {                 // 0.3% на пиксель за шаг
                star_state_[p] = (1 + esp_random() % 3) | STAR_RISING;
                star_bright_[p] = 0;
            }
        } else if (s & STAR_RISING) {                      // быстро разгорается
            star_bright_[p] += 8;
            if (star_bright_[p] >= 72 || (star_bright_[p] >= 40 && esp_random() % 3 == 0))
                star_state_[p] = s & STAR_COLOR;
        } else {                                           // медленно гаснет
            uint8_t v = star_bright_[p];
            v -= v / 12 + 1;
            if (v < 2) star_bright_[p] = star_state_[p] = 0;
            else star_bright_[p] = v;
        }
        uint8_t hue = star_state_[p] & STAR_COLOR;
        target_leds[p] = hue ? star_raw(hue, star_bright_[p]) : BLACK;
    }
    // Изредка — падающая звезда: фиолетовая голова с хвостом
    if (meteor_left_ <= 0 && frand() < 0.002f) {
        meteor_ = pixel_sticker(esp_random() % TOTAL_LEDS);
        const IVec all[6] = {{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}};
        do { meteor_dir_ = all[esp_random() % 6]; } while (meteor_dir_ == meteor_.n || meteor_dir_ == -meteor_.n);
        meteor_left_ = 7;
    }
    if (meteor_left_ > 0 && ++meteor_tick_ % 2 == 0) {     // шаг метеора — раз в 80 мс
        Sticker trail = meteor_;
        sticker_step(&meteor_, &meteor_dir_);
        meteor_left_--;
        int head = sticker_pixel(meteor_), tail = sticker_pixel(trail);
        if (tail >= 0) { star_state_[tail] = 3; star_bright_[tail] = 40; }   // хвост догорает сам
        if (head >= 0) target_leds[head] = star_raw(3, 110);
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
    if (effect == IDLE_FIRE) {
        for (auto &p : puffs_) p.alive = false;
        for (auto &sp : sparks_) sp.alive = false;
    }
    if (effect == IDLE_LIFE) life_seed();
    if (effect == IDLE_RAIN || effect == IDLE_MATRIX) for (auto &d : drops_) d = -1;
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
        for (int p = 0; p < TOTAL_LEDS; p++) star_bright_[p] = star_state_[p] = 0;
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
        if (elapsed > MATRIX_SPEED_MS) {
            falling_step(up, {170, 255, 170}, {0, 255, 40}, 0.80f, 0.25f, true);
            last_step_ms_ = now_ms;
        }
        break;
    case IDLE_SPARKLE:
        if (elapsed > SPARKLE_SPEED_MS) { sparkle_step(); last_step_ms_ = now_ms; }
        break;
    case IDLE_FIRE:
        if (elapsed >= 30) { fire_step(now_ms, up); last_step_ms_ = now_ms; }
        break;
    case IDLE_RAINBOW:
        rainbow_step(now_ms, up);
        break;
    case IDLE_LIFE:
        if (elapsed > 450) { life_step(); last_step_ms_ = now_ms; }
        break;
    case IDLE_RAIN:
        if (elapsed > 150) { falling_step(up, {40, 110, 255}, {40, 110, 255}, 0.72f, 0.12f, false); last_step_ms_ = now_ms; }
        break;
    case IDLE_FIREFLIES:
        if (elapsed > 120) { fireflies_step(); last_step_ms_ = now_ms; }
        break;
    case IDLE_AURORA:
        aurora_step(now_ms, up);
        break;
    case IDLE_STARS:
        if (elapsed >= 40) { stars_step(); last_step_ms_ = now_ms; }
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
        // Кривая в линейной яркости: в гамме нижняя треть волны проваливалась в ноль,
        // и куб полторы секунды стоял чёрным. Теперь на выдохе он чуть тлеет.
        float lin = 0.06f + 0.94f * wave * wave * (3.0f - 2.0f * wave);
        Color full = hsv2rgb(breath_hue_, 100, 100);
        float k = gamma_encode(lin) / 255.0f;
        fill_all_faces({(uint8_t)(full.r * k), (uint8_t)(full.g * k), (uint8_t)(full.b * k)});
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
    case IDLE_BREATH:
        return BRIGHT_IDLE_AMBIENT;
    case IDLE_STARS:
        return 255;     // звёзды сами задают сырую яркость ленты (до 72, как в сережках)
    default:
        return BRIGHT_IDLE;
    }
}
