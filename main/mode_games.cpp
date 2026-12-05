#include "modes.h"

#include "esp_random.h"

static const Color GAME_COLORS[3] = {RED, GREEN, BLUE};

static int random_color() { return esp_random() % 3; }
static int random_digit() { return (esp_random() % 6) + 1; }

// ============================================================ Кубик / Нарды ==

void DiceMode::enter(const Frame &f) {
    state_ = DEMO;
    timer_ms_ = f.now_ms;
    demo_digit_ = 1;
    demo_blank_ = false;
    color1_ = random_color();
    color2_ = random_color();
}

void DiceMode::update(const Frame &f, RenderParams &out) {
    out.brightness = BRIGHT_DICE;
    out.snap = true;
    uint32_t now = f.now_ms;

    switch (state_) {
    case DEMO:  // числа 1..6 по очереди
        if (!demo_blank_) {
            if (backgammon_) {
                draw_digit_range(0, 2, demo_digit_, GAME_COLORS[color1_]);
                draw_digit_range(3, 5, demo_digit_, GAME_COLORS[color2_]);
            } else {
                draw_digit_all_faces(demo_digit_, GAME_COLORS[color1_]);
            }
            if (now - timer_ms_ > DICE_DEMO_ON_MS) {
                if (demo_digit_ == 6) {
                    state_ = WAIT;
                } else {
                    demo_blank_ = true;
                    timer_ms_ = now;
                }
            }
        } else {
            fill_all_faces(BLACK);
            if (now - timer_ms_ > DICE_DEMO_OFF_MS) {
                demo_digit_++;
                color1_ = random_color();
                color2_ = random_color();
                demo_blank_ = false;
                timer_ms_ = now;
            }
        }
        break;

    case WAIT:
        if (f.shake) {
            state_ = CHAOS;
            shake_start_ms_ = now;
            timer_ms_ = 0;
        }
        break;

    case CHAOS:  // грани мигают случайными цветами
        if (now - timer_ms_ > DICE_CHAOS_SPEED_MS) {
            for (int face = 0; face < FACES_COUNT; face++) fill_face_solid(face, GAME_COLORS[random_color()]);
            timer_ms_ = now;
        }
        if (now - shake_start_ms_ > DICE_CHAOS_TIME_MS) state_ = RESULT;
        break;

    case RESULT:
        if (backgammon_) {
            int c1 = random_color();
            int c2;
            do { c2 = random_color(); } while (c2 == c1);   // кубики всегда разного цвета
            draw_digit_range(0, 2, random_digit(), GAME_COLORS[c1]);
            draw_digit_range(3, 5, random_digit(), GAME_COLORS[c2]);
        } else {
            draw_digit_all_faces(random_digit(), GAME_COLORS[random_color()]);
        }
        state_ = WAIT;
        break;
    }
}

// =================================================================== Да/Нет ==

void YesNoMode::enter(const Frame &f) {
    state_ = INTRO;
    timer_ms_ = f.now_ms;
    blink_ms_ = f.now_ms;
    toggle_ = false;
}

void YesNoMode::update(const Frame &f, RenderParams &out) {
    out.brightness = BRIGHT_ACTIVE;
    out.snap = true;
    uint32_t now = f.now_ms;

    switch (state_) {
    case INTRO: {  // красный/зелёный, постепенно замедляясь
        uint32_t elapsed = now - timer_ms_;
        if (elapsed > YESNO_INTRO_TIME_MS) {
            state_ = WAIT;
            break;
        }
        float p = (float)elapsed / YESNO_INTRO_TIME_MS;
        uint32_t period = 40 + (uint32_t)(p * p * p * 800);
        if (now - blink_ms_ > period) {
            toggle_ = !toggle_;
            blink_ms_ = now;
            fill_all_faces(toggle_ ? RED : GREEN);
        }
        break;
    }

    case WAIT:
        fill_all_faces(BLUE);
        if (f.shake) {
            state_ = THINKING;
            timer_ms_ = now;
            blink_ms_ = 0;
        }
        break;

    case THINKING:
        if (now - blink_ms_ > YESNO_THINK_BLINK_MS) {
            toggle_ = !toggle_;
            blink_ms_ = now;
            fill_all_faces(toggle_ ? RED : GREEN);
        }
        if (now - timer_ms_ > YESNO_THINK_TIME_MS) {
            state_ = RESULT;
            toggle_ = (esp_random() % 2) == 0;
        }
        break;

    case RESULT:
        fill_all_faces(toggle_ ? GREEN : RED);
        if (f.shake) {
            state_ = THINKING;
            timer_ms_ = now;
        }
        break;
    }
}

// ================================================================== Фонарик ==

void FlashlightMode::update(const Frame &f, RenderParams &out) {
    out.brightness = BRIGHT_FLASHLIGHT;
    out.snap = true;
    fill_all_faces(BLACK);
    fill_face_solid(2, WHITE);
    fill_face_solid(4, WHITE);
    fill_face_solid(5, WHITE);
}
