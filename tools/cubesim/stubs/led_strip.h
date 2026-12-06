#pragma once
#include <stdint.h>
// Заглушка: вывод на «ленту» пишется в sim_strip (байты, как уйдут в WS2812)
typedef void *led_strip_handle_t;
enum { LED_MODEL_WS2812 = 0, LED_STRIP_COLOR_COMPONENT_FMT_GRB = 0 };
struct led_strip_config_t { int strip_gpio_num, max_leds, led_model, color_component_format; };
struct led_strip_rmt_config_t { int resolution_hz; };
extern uint8_t sim_strip[256][3];
inline int led_strip_new_rmt_device(const led_strip_config_t *, const led_strip_rmt_config_t *, led_strip_handle_t *h) { *h = 0; return 0; }
inline int led_strip_set_pixel(led_strip_handle_t, int i, int r, int g, int b) { sim_strip[i][0] = r; sim_strip[i][1] = g; sim_strip[i][2] = b; return 0; }
inline int led_strip_refresh(led_strip_handle_t) { return 0; }
inline int led_strip_clear(led_strip_handle_t) { for (auto &p : sim_strip) p[0] = p[1] = p[2] = 0; return 0; }
