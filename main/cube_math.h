#pragma once
#include <math.h>
#include <stdint.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

struct Quat { float w, x, y, z; };
struct Vec3 { float x, y, z; };

inline float vec_dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

inline float quat_dot(Quat a, Quat b) { return a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z; }

inline Quat quat_conj(Quat q) { return {q.w, -q.x, -q.y, -q.z}; }

inline Quat quat_mul(Quat a, Quat b) {
    return {
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    };
}

inline Vec3 vec_normalized(Vec3 v) {
    float m = sqrtf(vec_dot(v, v));
    return m > 1e-6f ? Vec3{v.x / m, v.y / m, v.z / m} : Vec3{0, 0, 1};
}

inline void quat_normalize(Quat *q) {
    float mag = sqrtf(quat_dot(*q, *q));
    if (mag == 0) return;
    q->w /= mag; q->x /= mag; q->y /= mag; q->z /= mag;
}

// Нормализованная линейная интерполяция (nlerp) по кратчайшему пути
inline Quat quat_lerp(Quat cur, Quat target, float t) {
    if (quat_dot(cur, target) < 0) {
        target = {-target.w, -target.x, -target.y, -target.z};
    }
    Quat res = {
        cur.w + t * (target.w - cur.w),
        cur.x + t * (target.x - cur.x),
        cur.y + t * (target.y - cur.y),
        cur.z + t * (target.z - cur.z),
    };
    quat_normalize(&res);
    return res;
}

inline Vec3 rotate_vector(Vec3 v, Quat q) {
    float xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
    float xy = q.x * q.y, wz = q.w * q.z, xz = q.x * q.z;
    float wy = q.w * q.y, yz = q.y * q.z, wx = q.w * q.x;
    return {
        (1.0f - 2.0f * (yy + zz)) * v.x + (2.0f * (xy - wz)) * v.y + (2.0f * (xz + wy)) * v.z,
        (2.0f * (xy + wz)) * v.x + (1.0f - 2.0f * (xx + zz)) * v.y + (2.0f * (yz - wx)) * v.z,
        (2.0f * (xz - wy)) * v.x + (2.0f * (yz + wx)) * v.y + (1.0f - 2.0f * (xx + yy)) * v.z,
    };
}
