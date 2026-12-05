#pragma once
#include <stdint.h>
#include "cube_math.h"
#include "effects.h"
#include "leds.h"

// Что режим получает каждый кадр
struct Frame {
    uint32_t now_ms;
    Quat q;             // ориентация куба
    float motion;       // скорость поворота (условные единицы, как раньше)
    bool shake;         // куб трясут
};

// Что режим просит у рендера
struct RenderParams {
    float brightness = BRIGHT_ACTIVE;
    bool ramp = false;  // менять яркость плавно (иначе сразу)
    bool snap = false;  // без плавного перехода цветов
};

class Mode {
public:
    virtual ~Mode() = default;
    virtual const char *name() const = 0;
    virtual Color color() const = 0;    // цвет индикатора при переключении
    virtual void enter(const Frame &f) {}
    virtual void update(const Frame &f, RenderParams &out) = 0;
};

// ----------------------------------------------------------------------------
class GravityMode : public Mode {
public:
    const char *name() const override { return "gravity"; }
    Color color() const override { return {0, 255, 151}; }
    void enter(const Frame &f) override;
    void update(const Frame &f, RenderParams &out) override;

private:
    Quat displayed_ = {1, 0, 0, 0};
    uint32_t last_move_ms_ = 0;
    uint32_t last_idle_change_ms_ = 0;
    bool idle_ = false;
    IdleEffects idle_fx_;
};

// Кубик (один) и нарды (два кубика: грани 0-2 и 3-5)
class DiceMode : public Mode {
public:
    explicit DiceMode(bool backgammon) : backgammon_(backgammon) {}
    const char *name() const override { return backgammon_ ? "backgammon" : "dice"; }
    Color color() const override { return backgammon_ ? Color{255, 120, 0} : RED; }
    void enter(const Frame &f) override;
    void update(const Frame &f, RenderParams &out) override;

private:
    enum State { DEMO, WAIT, CHAOS, RESULT };
    bool backgammon_;
    State state_ = DEMO;
    uint32_t timer_ms_ = 0;
    uint32_t shake_start_ms_ = 0;
    int demo_digit_ = 1;
    bool demo_blank_ = false;
    int color1_ = 0, color2_ = 0;
};

class YesNoMode : public Mode {
public:
    const char *name() const override { return "yesno"; }
    Color color() const override { return BLUE; }
    void enter(const Frame &f) override;
    void update(const Frame &f, RenderParams &out) override;

private:
    enum State { INTRO, WAIT, THINKING, RESULT };
    State state_ = INTRO;
    uint32_t timer_ms_ = 0;
    uint32_t blink_ms_ = 0;
    bool toggle_ = false;
};

class FlashlightMode : public Mode {
public:
    const char *name() const override { return "flashlight"; }
    Color color() const override { return WHITE; }
    void update(const Frame &f, RenderParams &out) override;
};
