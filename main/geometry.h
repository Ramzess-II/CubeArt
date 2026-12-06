#pragma once
// ============================================================================
//  Геометрия поверхности куба: где физически находится каждый светодиод.
//  Куб 3×3×3: каждый пиксель — «наклейка» на внешнем кубике (cell ∈ {-1,0,1}³)
//  с нормалью n грани. Это позволяет ходить по поверхности и через рёбра.
// ============================================================================
#include <stdint.h>
#include "config.h"
#include "cube_math.h"

struct IVec { int8_t x, y, z; };

inline IVec operator+(IVec a, IVec b) { return {(int8_t)(a.x + b.x), (int8_t)(a.y + b.y), (int8_t)(a.z + b.z)}; }
inline IVec operator-(IVec a) { return {(int8_t)-a.x, (int8_t)-a.y, (int8_t)-a.z}; }
inline bool operator==(IVec a, IVec b) { return a.x == b.x && a.y == b.y && a.z == b.z; }
inline Vec3 to_vec3(IVec a) { return {(float)a.x, (float)a.y, (float)a.z}; }

struct Sticker {
    IVec cell;  // кубик
    IVec n;     // нормаль грани
};

void geometry_init();

Vec3 face_normal(int face);
IVec face_normal_i(int face);
int face_of_normal(IVec n);
// Направления «следующий столбец» и «следующая строка» внутри грани
void face_axes(int face, IVec *col, IVec *row);

Sticker pixel_sticker(int pixel);
int sticker_pixel(const Sticker &s);
// Шаг на соседний пиксель в направлении dir (касательном к грани).
// На ребре пиксель переходит на соседнюю грань, и dir поворачивается вместе с ним.
void sticker_step(Sticker *s, IVec *dir);

// Центр пикселя в координатах куба (грань на расстоянии 1.5 от центра)
Vec3 pixel_position(int pixel);
// Соседи пикселя (до 8, включая диагональ и через рёбра)
int pixel_neighbors(int pixel, int out[8]);

// Грань, которая смотрит вверх (up — вектор «вверх» в координатах куба), или -1
int face_up(Vec3 up, float min_cos = FACE_UP_COS);

// Грань сверху с защитой от дребезга
class FaceTracker {
public:
    // Возвращает true, когда устойчивая верхняя грань сменилась
    bool update(Vec3 up, uint32_t now_ms);
    int stable() const { return stable_; }
    void reset() { stable_ = candidate_ = -1; }

private:
    int stable_ = -1;
    int candidate_ = -1;
    uint32_t since_ms_ = 0;
};
