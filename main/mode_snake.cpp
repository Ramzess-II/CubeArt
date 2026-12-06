#include "modes.h"

#include <math.h>
#include "esp_random.h"
#include "geometry.h"

static constexpr Color SNAKE_HEAD = {200, 255, 0};
static constexpr Color SNAKE_BODY = {0, 220, 0};
static constexpr Color FOOD = RED;

static Color scale(Color c, float k) {
    if (k < 0) k = 0;
    if (k > 1) k = 1;
    return {(uint8_t)(c.r * k), (uint8_t)(c.g * k), (uint8_t)(c.b * k)};
}

void SnakeMode::enter(const Frame &f) { start(f); }

void SnakeMode::start(const Frame &f) {
    int top = face_up(f.up, 0.5f);
    if (top < 0) top = 0;
    int center = top * LEDS_PER_FACE + 4;
    head_ = pixel_sticker(center);
    IVec row;
    face_axes(top, &dir_, &row);
    body_[0] = center;
    len_ = 1;
    grow_ = 2;          // стартовая длина 3
    eaten_ = 0;
    place_food();
    state_ = READY;
    timer_ms_ = f.now_ms;
}

// Змейка ползёт «под горку»: выбираем касательное направление, ближе всего к гравитации
void SnakeMode::steer(Vec3 up) {
    Vec3 down = {-up.x, -up.y, -up.z};
    const IVec all[6] = {{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}};
    IVec best = dir_;
    float best_dot = SNAKE_TILT;
    for (const IVec &d : all) {
        if (d == head_.n || d == -head_.n || d == -dir_) continue;  // нормаль и разворот нельзя
        float dot = vec_dot(to_vec3(d), down);
        if (dot > best_dot) { best_dot = dot; best = d; }
    }
    dir_ = best;
}

bool SnakeMode::move() {
    Sticker s = head_;
    IVec d = dir_;
    sticker_step(&s, &d);
    int p = sticker_pixel(s);
    bool eat = (p == food_);
    bool grows = eat || grow_ > 0;

    int check = grows ? len_ : len_ - 1;    // хвост уползёт, если не растём
    for (int i = 0; i < check; i++) if (body_[i] == p) return false;

    if (grows && len_ < TOTAL_LEDS) len_++;
    for (int i = len_ - 1; i > 0; i--) body_[i] = body_[i - 1];
    body_[0] = p;
    if (grow_ > 0) grow_--;
    head_ = s;
    dir_ = d;

    if (eat) {
        eaten_++;
        if (!place_food()) return false;   // всё поле занято — конец (победа)
    }
    return true;
}

bool SnakeMode::place_food() {
    int free_cells[TOTAL_LEDS];
    int n = 0;
    for (int p = 0; p < TOTAL_LEDS; p++) {
        bool busy = false;
        for (int i = 0; i < len_; i++) if (body_[i] == p) { busy = true; break; }
        if (!busy) free_cells[n++] = p;
    }
    if (n == 0) { food_ = -1; return false; }
    food_ = free_cells[esp_random() % n];
    return true;
}

void SnakeMode::draw(uint32_t now) {
    fill_all_faces(BLACK);
    if (food_ >= 0 && (now / 200) % 4 != 0) target_leds[food_] = FOOD;   // еда подмигивает
    for (int i = len_ - 1; i >= 0; i--) {
        float k = 1.0f - 0.7f * i / (len_ > 1 ? len_ - 1 : 1);
        target_leds[body_[i]] = i == 0 ? SNAKE_HEAD : scale(SNAKE_BODY, k);
    }
}

void SnakeMode::update(const Frame &f, RenderParams &out) {
    out.brightness = BRIGHT_ACTIVE;
    out.snap = false;
    uint32_t now = f.now_ms;

    switch (state_) {
    case READY:   // голова мигает секунду
        fill_all_faces(BLACK);
        if ((now / 150) % 2) target_leds[body_[0]] = SNAKE_HEAD;
        if (food_ >= 0) target_leds[food_] = FOOD;
        out.snap = true;
        if (now - timer_ms_ > 1000) { state_ = PLAY; last_step_ms_ = now; }
        break;

    case PLAY: {
        int step_ms = SNAKE_START_MS - eaten_ * SNAKE_SPEEDUP_MS;
        if (step_ms < SNAKE_MIN_MS) step_ms = SNAKE_MIN_MS;
        if (now - last_step_ms_ >= (uint32_t)step_ms) {
            last_step_ms_ = now;
            steer(f.up);
            if (!move()) { state_ = DEAD; timer_ms_ = now; }
        }
        draw(now);
        break;
    }

    case DEAD:    // змейка мигает красным
        out.snap = true;
        fill_all_faces(BLACK);
        if (((now - timer_ms_) / 250) % 2 == 0) for (int i = 0; i < len_; i++) target_leds[body_[i]] = RED;
        if (now - timer_ms_ > 1500) { state_ = SCORE; timer_ms_ = now; }
        break;

    case SCORE:   // сколько съедено: столько зелёных пикселей подряд
        out.snap = true;
        for (int p = 0; p < TOTAL_LEDS; p++) target_leds[p] = p < eaten_ ? SNAKE_BODY : BLACK;
        if (now - timer_ms_ > 3500) state_ = WAIT;
        break;

    case WAIT: {  // тряхните — новая игра
        float pulse = 0.5f + 0.5f * sinf(now * 2.0f * (float)M_PI / 1500.0f);
        fill_all_faces(scale(SNAKE_BODY, 0.05f + 0.25f * pulse));
        out.snap = true;
        if (f.shake) start(f);
        break;
    }
    }
}
