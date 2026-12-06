// ============================================================================
//  Прогон настоящего кода эффектов и режимов на ПК (см. tools/effect_sim.py).
//    cubesim idle <номер заставки> <секунды> <файл>
//    cubesim mode <имя режима> <секунды> <файл>
//  Файл: кадры по 10 мс — кватернион (4 float), яркость (float), 54×3 байта ленты.
// ============================================================================
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <random>
#include "modes.h"

uint8_t sim_strip[256][3];
static std::mt19937 rng(12345);
uint32_t esp_random(void) { return rng(); }

// --- настройки в памяти вместо NVS
void settings_init() {}
bool settings_load_mode(uint8_t *) { return false; }
void settings_save_mode(uint8_t) {}
bool settings_load_lamp(LampSettings *) { return false; }
void settings_save_lamp(const LampSettings &) {}
bool settings_load_imu_offsets(ImuOffsets *) { return false; }
void settings_save_imu_offsets(const ImuOffsets &) {}

static float smooth(float a, float b, float x) {
    float t = (x - a) / (b - a);
    t = t < 0 ? 0 : (t > 1 ? 1 : t);
    return t * t * (3 - 2 * t);
}

// Сценарий движения (как motion_script в effect_sim.py): наклон 60° вокруг X мира,
// пауза, резкий возврат, покой, тряска вдоль X мира 4 Гц ~1g, покой.
static void motion(float t, Quat *q, Vec3 *acc_world) {
    float ang = 0;
    if (t >= 1.0f && t < 1.6f) ang = 60 * smooth(1.0f, 1.6f, t);
    else if (t >= 1.6f && t < 3.0f) ang = 60;
    else if (t >= 3.0f && t < 3.25f) ang = 60 * (1 - smooth(3.0f, 3.25f, t));
    float h = ang * (float)M_PI / 360.0f;
    *q = {cosf(h), sinf(h), 0, 0};
    *acc_world = {0, 0, 0};
    if (t >= 5.0f && t < 6.0f) acc_world->x = sinf(2 * (float)M_PI * 4 * (t - 5.0f));
}

int main(int argc, char **argv) {
    if (argc < 5) { fprintf(stderr, "usage: cubesim idle|mode <id> <seconds> <out>\n"); return 1; }
    bool idle = strcmp(argv[1], "idle") == 0;
    float seconds = (float)atof(argv[3]);
    FILE *out = fopen(argv[4], "wb");
    geometry_init();
    leds_init();

    static IdleEffects fx;
    static GravityMode gravity;
    static DiceMode dice(false);
    static DiceMode backgammon(true);
    static YesNoMode yesno;
    static SnakeMode snake;
    static LampMode lamp;
    static LevelMode level;
    static LiquidMode liquid;
    Mode *const modes[] = {&gravity, &dice, &backgammon, &yesno, &snake, &lamp, &level, &liquid};
    Mode *mode = nullptr;
    if (idle) {
        fx.start((IdleEffect)atoi(argv[2]), 0, true);
    } else {
        for (Mode *m : modes) if (strcmp(m->name(), argv[2]) == 0) mode = m;
        if (!mode) { fprintf(stderr, "unknown mode %s\n", argv[2]); return 1; }
    }

    float brightness = BRIGHT_ACTIVE;
    Quat q_prev = {1, 0, 0, 0};
    int linacc_hits = 0;
    bool entered = false;
    for (uint32_t now = 0; now < seconds * 1000; now += FRAME_DELAY_MS) {
        Quat q = {1, 0, 0, 0};
        Vec3 aw = {0, 0, 0};
        RenderParams rp;
        if (idle) {
            fx.step(now, {0, 0, 1});
            rp.brightness = fx.brightness();
            rp.ramp = false;
        } else {
            motion(now / 1000.0f, &q, &aw);
            Quat iq = quat_conj(q);
            Vec3 lin = rotate_vector(aw, iq);
            float lin_g = sqrtf(vec_dot(lin, lin));
            float mot = (fabsf(q.w - q_prev.w) + fabsf(q.x - q_prev.x) + fabsf(q.y - q_prev.y) +
                         fabsf(q.z - q_prev.z)) * 1000.0f;
            q_prev = q;
            if (lin_g > SHAKE_LINACC_G) linacc_hits += 2;
            else if (linacc_hits > 0) linacc_hits--;
            bool shake = mot > SHAKE_THRESHOLD || linacc_hits >= 2 * SHAKE_LINACC_HITS;
            if (shake) linacc_hits = 0;
            Frame f = {now, q, rotate_vector({0, 0, 1}, iq), lin, mot, shake};
            if (!entered) { mode->enter(f); entered = true; }
            mode->update(f, rp);
        }
        if (rp.ramp) {
            if (brightness < rp.brightness) brightness = fminf(brightness + BRIGHT_RAMP_STEP, rp.brightness);
            if (brightness > rp.brightness) brightness = fmaxf(brightness - BRIGHT_RAMP_STEP, rp.brightness);
        } else {
            brightness = rp.brightness;
        }
        leds_render(brightness, rp.snap);
        float hdr[5] = {q.w, q.x, q.y, q.z, brightness};
        fwrite(hdr, sizeof(hdr), 1, out);
        fwrite(sim_strip, 3, TOTAL_LEDS, out);
    }
    fclose(out);
    return 0;
}
