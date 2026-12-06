"""
Симулятор эффектов куба на ПК: раскадровки и графики, чтобы оценить анимацию
без прошивки.

    python tools/effect_sim.py fire  [--old]   -> sim_out/fire_*.png
    python tools/effect_sim.py liquid [--old]  -> sim_out/liquid_*.png

Геометрия та же, что в main/geometry.cpp (наклейки на кубиках 3×3×3).
Сглаживание светодиодов — как в leds.cpp: в линейной яркости, LED_SMOOTHING за 10 мс.
"""
import math
import random
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFilter

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "sim_out"

# ------------------------------------------------------------------ Геометрия
LAYOUT = [  # normal, col, row — копия main/geometry.cpp
    ((0, 0, -1), (0, -1, 0), (-1, 0, 0)),
    ((0, -1, 0), (1, 0, 0), (0, 0, 1)),
    ((1, 0, 0), (0, 1, 0), (0, 0, 1)),
    ((0, 1, 0), (-1, 0, 0), (0, 0, 1)),
    ((-1, 0, 0), (0, -1, 0), (0, 0, 1)),
    ((0, 0, 1), (0, 1, 0), (-1, 0, 0)),
]
SERPENTINE = True
N = 54


def add(a, b):
    return tuple(a[i] + b[i] for i in range(3))


def neg(a):
    return tuple(-v for v in a)


def inside(c):
    return all(abs(v) <= 1 for v in c)


stickers = []
for n, col, row in LAYOUT:
    for k in range(9):
        r, c = k // 3, k % 3
        if SERPENTINE and r % 2:
            c = 2 - c
        cell = tuple(n[i] + col[i] * (c - 1) + row[i] * (r - 1) for i in range(3))
        stickers.append((cell, n))
lookup = {s: i for i, s in enumerate(stickers)}


def step(s, d):
    cell, n = s
    nxt = add(cell, d)
    if inside(nxt):
        return (nxt, n), d
    return (cell, d), neg(n)


AXES = [(1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)]
neighbors = []
for p, s in enumerate(stickers):
    out = []
    tang = [a for a in AXES if a != s[1] and a != neg(s[1])]
    for d in tang:
        s1, d1 = step(s, d)
        q = lookup.get(s1)
        if q is not None and q != p and q not in out:
            out.append(q)
        for d2 in tang:
            if d2 == d or d2 == neg(d):
                continue
            if s1[1] == d2 or s1[1] == neg(d2):
                continue
            s2, _ = step(s1, d2)
            q = lookup.get(s2)
            if q is not None and q != p and q not in out:
                out.append(q)
    neighbors.append(out)

POS = np.array([[s[0][i] + 0.5 * s[1][i] for i in range(3)] for s in stickers], float)
NORM = np.array([s[1] for s in stickers], float)

# ------------------------------------------------------------------ Светодиоды
GAMMA = 2.2


class Strip:
    """target (0..255, как target_leds) -> current в линейной яркости, как leds.cpp"""

    def __init__(self):
        self.target = np.zeros((N, 3))
        self.cur = np.zeros((N, 3))

    def tick(self, k=0.15, snap=False):
        lin = (self.target / 255.0) ** GAMMA
        if snap:
            self.cur = lin
        else:
            self.cur += (lin - self.cur) * k

    def display(self):
        """Цвет для экрана: линейная яркость диода -> sRGB"""
        return np.clip(self.cur, 0, 1) ** (1 / GAMMA) * 255


# ------------------------------------------------------------------ Рендер
def rot_matrix(axis, ang):
    x, y, z = axis
    c, s = math.cos(ang), math.sin(ang)
    C = 1 - c
    return np.array([[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
                     [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
                     [z * x * C - y * s, z * y * C + x * s, c + z * z * C]])


def view_matrix(yaw, pitch):
    Ry = rot_matrix((0, 0, 1), math.radians(yaw))
    Rx = rot_matrix((1, 0, 0), math.radians(pitch))
    return Rx @ Ry


def draw_cube(img, cx, cy, scale, colors, R_cube, V, glow=True):
    """R_cube: ориентация куба в мире (кубовые координаты -> мир, z мира вверх).
    V: матрица вида (мир -> экран: x вправо, y вверх, z на зрителя)."""
    M = V @ R_cube
    polys = []
    for p, (cell, n) in enumerate(stickers):
        nv = M @ np.array(n, float)
        if nv[2] <= 0.05:
            continue
        tang = [a for a in AXES if a != n and a != neg(n)][::2]
        u, v = np.array(tang[0], float), np.array(tang[1], float)
        c = POS[p]
        corners = []
        for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
            w = M @ (c + 0.46 * a * u + 0.46 * b * v)
            corners.append((cx + w[0] * scale, cy - w[1] * scale))
        depth = (M @ c)[2]
        shade = 0.55 + 0.45 * nv[2]
        polys.append((depth, corners, colors[p], shade))
    polys.sort(key=lambda t: t[0])
    d = ImageDraw.Draw(img)
    for _, corners, col, shade in polys:
        d.polygon(corners, fill=tuple(int(min(255, v)) for v in col), outline=(25, 25, 25))
    # контур куба (неосвещённые наклейки видно как тёмно-серые)


def frame_image(colors, R_cube, views, size=220, bg=(8, 8, 10)):
    img = Image.new("RGB", (size * len(views), size), bg)
    for i, V in enumerate(views):
        # тёмные «пустые» наклейки чуть подсветим, чтобы видеть форму куба
        cols = np.maximum(colors, 18)
        draw_cube(img, size * i + size / 2, size / 2 + 8, size * 0.19, cols, R_cube, V)
    return img


def storyboard(frames, labels, path, cols=8):
    w, h = frames[0].size
    rows = (len(frames) + cols - 1) // cols
    sheet = Image.new("RGB", (w * cols, (h + 16) * rows), (0, 0, 0))
    d = ImageDraw.Draw(sheet)
    for i, (f, lab) in enumerate(zip(frames, labels)):
        x, y = (i % cols) * w, (i // cols) * (h + 16)
        sheet.paste(f, (x, y + 16))
        d.text((x + 4, y + 2), lab, fill=(200, 200, 200))
    sheet.save(path)
    print("->", path)


def time_plot(series, names, colors, path, dt_ms, title, w=900, h=260):
    """Простые графики яркости во времени (0..1)"""
    img = Image.new("RGB", (w, h * len(series)), (12, 12, 12))
    d = ImageDraw.Draw(img)
    for k, (s, name) in enumerate(zip(series, names)):
        y0 = k * h
        d.text((6, y0 + 4), f"{title}: {name}", fill=(220, 220, 220))
        d.line([(0, y0 + h - 10), (w, y0 + h - 10)], fill=(60, 60, 60))
        for j, line in enumerate(s):
            pts = [(i * w / len(line), y0 + h - 10 - v * (h - 30)) for i, v in enumerate(line)]
            d.line(pts, fill=colors[j], width=1)
    img.save(path)
    print("->", path)


# ================================================================== Огонь
def clamp01(v):
    return min(1.0, max(0.0, v))


def fire_old(heat, up):
    h = POS @ up
    nxt = np.zeros(N)
    for p in range(N):
        below = [q for q in neighbors[p] if h[q] < h[p] - 0.3]
        if not below:
            src = 0.25 + 0.3 * random.random() if random.random() < 0.25 else 0.6 + 0.4 * random.random()
        else:
            src = sum(heat[q] for q in below) / len(below) * (0.45 + 0.40 * random.random())
        nxt[p] = heat[p] * 0.25 + src * 0.75
    return nxt


def fire_color_old(t):
    return (255 * clamp01(t * 2), 170 * clamp01(t * 2.6 - 0.8), 60 * clamp01(t * 3 - 2.2))


def run_fire(step_fn, color_fn, name, step_ms=60, seconds=6.0, state_init=None):
    random.seed(1)
    up = np.array([0, 0, 1.0])
    strip = Strip()
    state = state_init() if state_init else np.zeros(N)
    frames, labels = [], []
    views = [view_matrix(30, -62), view_matrix(210, -62)]
    t = 0
    last = -step_ms
    h = POS @ up
    side = [p for p in range(N) if abs(NORM[p][2]) < 0.5]
    rows = {lv: [p for p in side if abs(h[p] - lv) < 0.1] for lv in (-1, 0, 1)}
    top = [p for p in range(N) if NORM[p][2] > 0.5]
    trace = {"низ": [], "середина": [], "верх": [], "крышка": []}
    one = {"низ": [], "середина": [], "верх": [], "крышка": []}
    while t < seconds * 1000:
        if t - last >= step_ms:
            last = t
            state, cols = step_fn(state, up, t)
            strip.target = np.array(cols, float)
        strip.tick()
        disp = strip.display()
        lum = (strip.cur @ np.array([0.3, 0.6, 0.1]))
        for key, idx in (("низ", rows[-1]), ("середина", rows[0]), ("верх", rows[1]), ("крышка", top)):
            trace[key].append(float(lum[idx].mean()))
            one[key].append(float(lum[idx[1]]))
        if t >= 1000 and t % 100 == 0 and len(frames) < 32:
            frames.append(frame_image(disp, np.eye(3), views))
            labels.append(f"{t} ms")
        t += 10
    OUT.mkdir(exist_ok=True)
    storyboard(frames, labels, OUT / f"fire_{name}_board.png", cols=4)
    keys = list(trace)
    time_plot([[trace[k] for k in keys], [one[k] for k in keys]],
              ["средняя яркость рядов", "один пиксель каждого ряда"],
              [(255, 60, 30), (255, 160, 0), (255, 240, 120), (120, 160, 255)],
              OUT / f"fire_{name}_plot.png", 10, "огонь " + name)


def fire_old_wrap(state, up, t):
    state = fire_old(state, up)
    return state, [fire_color_old(v) for v in state]


# ================================================================== Жидкость
def smoothstep(a, b, x):
    t = clamp01((x - a) / (b - a))
    return t * t * (3 - 2 * t)


def motion_script(t):
    """Сценарий движения: ориентация куба (куб -> мир) и ускорение в мире, g.
    Наклон 60°, пауза, резкий возврат, покой, тряска вбок, покой."""
    ang = 0.0
    if 1.0 <= t < 1.6:
        ang = 60 * smoothstep(1.0, 1.6, t)
    elif 1.6 <= t < 3.0:
        ang = 60
    elif 3.0 <= t < 3.25:
        ang = 60 * (1 - smoothstep(3.0, 3.25, t))
    R = rot_matrix((1, 0, 0), math.radians(ang))
    acc = np.zeros(3)
    if 5.0 <= t < 6.0:  # тряска вдоль мировой x: 4 Гц, ~1g
        acc[0] = 1.0 * math.sin(2 * math.pi * 4 * (t - 5.0))
    return R, acc


class LiquidOld:
    def __init__(self, up):
        self.surface = up.copy()
        self.vel = np.zeros(3)

    def update(self, t_ms, up, lin_acc):
        K, DAMP, KICK = 0.06, 0.10, 0.08
        self.vel += (up - self.surface) * K - self.vel * DAMP - lin_acc * KICK
        s = self.surface + self.vel
        self.surface = s / np.linalg.norm(s)
        t = t_ms / 1000
        cols = []
        for p in range(N):
            pos = POS[p]
            wave = 0.08 * math.sin(t * 3 + pos[0] * 2.1 + pos[1] * 1.3 + pos[2] * 0.7)
            depth = -(pos @ self.surface + wave)
            if depth < 0:
                cols.append((0, 0, 0))
            elif depth < 0.45:
                cols.append((40, 190, 255))
            else:
                k = 1 - min((depth - 0.45) / 1.5, 0.6)
                cols.append((0, 50 * k, 255 * k))
        return cols, False


def run_liquid(cls, name, seconds=8.0):
    random.seed(2)
    strip = Strip()
    views = [view_matrix(25, -75), view_matrix(205, -75)]
    R0, _ = motion_script(0)
    sim = cls(R0.T @ np.array([0, 0, 1.0]))
    frames, labels = [], []
    t = 0
    while t < seconds * 1000:
        R, acc = motion_script(t / 1000)
        up = R.T @ np.array([0, 0, 1.0])
        lin = R.T @ acc
        cols, snap = sim.update(t, up, lin)
        strip.target = np.array(cols, float)
        strip.tick(snap=snap)
        if t >= 800 and t % 150 == 0 and len(frames) < 48:
            frames.append(frame_image(strip.display(), R, views))
            labels.append(f"{t} ms")
        t += 10
    OUT.mkdir(exist_ok=True)
    storyboard(frames, labels, OUT / f"liquid_{name}_board.png", cols=6)


# ================================================================== Новый огонь
def frame_basis(up):
    """Два горизонтальных орта для заданного «вверх»"""
    a = np.array([1.0, 0, 0]) if abs(up[0]) < 0.9 else np.array([0, 1.0, 0])
    e1 = a - up * (a @ up)
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(up, e1)
    return e1, e2


def fire_palette(t):
    t = clamp01(t)
    return (255 * clamp01(t * 2.4), 235 * clamp01(t * 2.2 - 0.75) ** 1.3, 120 * clamp01(t * 3 - 2.3))


class FireNew:
    """Языки пламени: высота пламени по кругу (азимуту) — сумма бегущих волн;
    снизу вверх убегают «выбросы» жара; изредка взлетает искра."""

    def __init__(self):
        self.puffs = []      # [азимут, высота, скорость, сила]
        self.sparks = []     # [азимут, высота, скорость]

    def __call__(self, state, up, t_ms):
        t = t_ms / 1000
        e1, e2 = frame_basis(up)
        dt = 0.03
        if random.random() < 4.0 * dt:
            self.puffs.append([random.uniform(-math.pi, math.pi), 0.0, random.uniform(2.2, 3.4), random.uniform(0.5, 0.9)])
        if random.random() < 0.5 * dt:
            self.sparks.append([random.uniform(-math.pi, math.pi), 1.0, random.uniform(1.8, 2.6)])
        for pf in self.puffs:
            pf[1] += pf[2] * dt
        self.puffs = [pf for pf in self.puffs if pf[1] < 4.2]
        for s in self.sparks:
            s[1] += s[2] * dt
        self.sparks = [s for s in self.sparks if s[1] < 4.0]

        cols = []
        for p in range(N):
            pos = POS[p]
            h = pos @ up
            x, y = pos @ e1, pos @ e2
            phi = math.atan2(y, x)
            r = math.hypot(x, y)
            z = h + 1.5                                    # 0 у пола … 3 на крышке
            if h > 1.4:                                    # крышка: центр «дальше» от огня
                z = 3.0 + (1.45 - r) * 0.55
            flame = (1.55 + 0.45 * math.sin(2 * phi + 1.7 * t) + 0.35 * math.sin(3 * phi - 2.6 * t + 1)
                     + 0.25 * math.sin(5 * phi + 4.3 * t + 2) + 0.15 * math.sin(7 * t + phi * 1.0))
            heat = clamp01(0.92 - z / max(flame, 0.4)) ** 0.9
            heat *= 0.78 + 0.22 * math.sin(9 * t + p * 1.7) * math.sin(5.3 * t + p * 0.9)  # мелкое мерцание
            for a, zh, _, k in self.puffs:
                d = math.atan2(math.sin(phi - a), math.cos(phi - a))
                g = math.exp(-(d / 0.5) ** 2 - ((z - zh) / 0.6) ** 2)
                heat += k * g * clamp01(1.25 - zh / 3.6)
            c = list(fire_palette(heat))
            for a, zh, _ in self.sparks:
                d = math.atan2(math.sin(phi - a), math.cos(phi - a))
                g = math.exp(-(d / 0.35) ** 2 - ((z - zh) / 0.35) ** 2)
                c = [min(255, c[0] + 255 * g), min(255, c[1] + 230 * g), min(255, c[2] + 90 * g)]
            cols.append(c)
        return state, cols


# ================================================================== Новая жидкость
class LiquidNew:
    """Нормаль поверхности — маятник (≈1.2 Гц, затухает за 2–3 качания);
    рывки раскачивают его и добавляют «волнение», которое потом успокаивается.
    Край воды сглажен по глубине — пиксели не мигают на границе."""

    def __init__(self, up):
        self.s = up.copy()
        self.v = np.zeros(3)
        self.energy = 0.0
        self.prev_up = up.copy()

    def update(self, t_ms, up, lin_acc):
        dt = 0.01
        w = 2 * math.pi * 1.1
        zeta = 0.12
        a = lin_acc.copy()
        if np.linalg.norm(a) < 0.08:
            a[:] = 0
        # вода отстаёт от поворота куба: целевая нормаль = up, ускорение отклоняет её против рывка
        target = up - 0.6 * a
        target /= np.linalg.norm(target)
        acc = (target - self.s) * w * w - 2 * zeta * w * self.v
        self.v += acc * dt
        self.v -= self.s * (self.v @ self.s)               # двигаемся по сфере
        self.s = self.s + self.v * dt
        self.s /= np.linalg.norm(self.s)
        # не даём поверхности опрокинуться дальше 55° от горизонта
        c = self.s @ up
        if c < 0.57:
            perp = self.s - up * c
            perp /= np.linalg.norm(perp)
            self.s = up * 0.57 + perp * math.sqrt(1 - 0.57 ** 2)
        turn = np.linalg.norm(up - self.prev_up) / dt
        self.prev_up = up.copy()
        self.energy = min(1.0, self.energy * 0.985 + 0.004 * np.linalg.norm(self.v) * 10 + 0.02 * np.linalg.norm(a)
                          + 0.002 * turn)
        t = t_ms / 1000
        e1, e2 = frame_basis(self.s)
        amp = 0.07 + 0.45 * self.energy
        cols = []
        for p in range(N):
            pos = POS[p]
            x, y = pos @ e1, pos @ e2
            phi = math.atan2(y, x)
            # волны бегут по кругу вдоль кромки — соседние пиксели движутся согласованно
            wave = amp * (0.7 * math.sin(2 * phi - 1.6 * t) + 0.3 * math.sin(3 * phi + 2.3 * t + 1))
            depth = -(pos @ self.s) - wave
            cover = smoothstep(-0.35, 0.35, depth)
            surf = math.exp(-(depth / 0.45) ** 2)              # светлая кромка у поверхности
            deep = clamp01(depth / 2.2)
            r = 0 + 70 * surf
            g = 120 - 85 * deep + 110 * surf
            b = 255 - 90 * deep
            foam = self.energy * clamp01(1 - abs(depth) / 0.35) * (0.5 + 0.5 * math.sin(9 * t + p * 2.3))
            k = cover
            r, g, b = r * k + 190 * foam, g * k + 230 * foam, b * k + 255 * foam
            cols.append((min(255, r), min(255, g), min(255, b)))
        return cols, False


# ================================================================== Код прошивки
IDLE_NAMES = ["rubik", "matrix", "sparkle", "breath", "fire", "rainbow", "life", "rain",
              "fireflies", "aurora", "stars"]
CUBESIM = ROOT / "tools" / "cubesim" / "cubesim.exe"


def run_firmware(kind, ident, seconds, every_ms, count, start_ms=0, cols=6):
    """Прогоняет настоящий код прошивки (tools/cubesim) и рисует раскадровку.
    Цвет на картинке — то, что реально уйдёт в светодиоды, с учётом яркости
    и округления до целых (на низкой яркости видно ступеньки)."""
    import subprocess
    OUT.mkdir(exist_ok=True)
    name = IDLE_NAMES[int(ident)] if kind == "idle" else ident
    binf = OUT / f"{kind}_{name}.bin"
    subprocess.run([str(CUBESIM), kind, str(ident), str(seconds), str(binf)], check=True)
    raw = binf.read_bytes()
    rec = 20 + N * 3
    nfr = len(raw) // rec
    views = [view_matrix(30, -62), view_matrix(210, -62)] if kind == "idle" else \
        [view_matrix(25, -75), view_matrix(205, -75)]
    frames, labels = [], []
    lum_trace = []
    # экранная шкала: самый яркий байт за прогон = белый, чтобы был виден весь диапазон
    allb = np.frombuffer(raw[:nfr * rec], np.uint8).reshape(nfr, rec)[:, 20:]
    ref = max(float(allb.max()), 1.0)
    for i in range(nfr):
        hdr = np.frombuffer(raw[i * rec:i * rec + 20], np.float32)
        # глаз усредняет несколько кадров (дизеринг): берём среднее за последние 40 мс
        acc = []
        for j in range(max(0, i - 3), i + 1):
            acc.append(np.frombuffer(raw[j * rec + 20:(j + 1) * rec], np.uint8).reshape(N, 3).astype(float))
        leds = np.mean(acc, axis=0)
        bright = max(float(hdr[4]), 1.0)
        lin = np.clip(leds / ref, 0, 1)
        lum_trace.append(leds[:, 0] * 0.3 + leds[:, 1] * 0.6 + leds[:, 2] * 0.1)
        t = i * 10
        if t >= start_ms and (t - start_ms) % every_ms == 0 and len(frames) < count:
            w, x, y, z = (float(v) for v in hdr[:4])
            R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                          [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                          [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
            frames.append(frame_image(lin ** (1 / GAMMA) * 255, R, views))
            labels.append(f"{t} ms  br {bright:.0f}  max {ref:.0f}")
    binf.unlink()
    storyboard(frames, labels, OUT / f"{kind}_{name}_board.png", cols=cols)
    # график: сырые байты нескольких пикселей — видно ступеньки и ритм
    tr = np.array(lum_trace)
    pick = [4, 13, 22, 31, 40]
    peak = max(tr[:, pick].max(), 1)
    time_plot([[list(tr[:, p] / peak) for p in pick]], [f"байты пикселей {pick}, максимум {peak:.0f}"],
              [(255, 80, 80), (80, 255, 80), (80, 160, 255), (255, 220, 60), (220, 120, 255)],
              OUT / f"{kind}_{name}_plot.png", 10, name)


# ================================================================== main
if __name__ == "__main__":
    what = sys.argv[1] if len(sys.argv) > 1 else "fire"
    old = "--old" in sys.argv
    if what == "idle":     # python tools/effect_sim.py idle <номер|имя> [шаг_мс] [кадров] [секунд]
        ident = sys.argv[2]
        if not ident.isdigit():
            ident = str(IDLE_NAMES.index(ident))
        every = int(sys.argv[3]) if len(sys.argv) > 3 else 150
        count = int(sys.argv[4]) if len(sys.argv) > 4 else 36
        secs = float(sys.argv[5]) if len(sys.argv) > 5 else (count * every + 1500) / 1000
        run_firmware("idle", ident, secs, every, count, start_ms=1000)
    elif what == "mode":   # python tools/effect_sim.py mode <имя>
        run_firmware("mode", sys.argv[2], 8, 150, 48, start_ms=800)
    elif what == "fire":
        if old:
            run_fire(fire_old_wrap, None, "old")
        else:
            run_fire(FireNew(), None, "new", step_ms=30)
    elif what == "liquid":
        run_liquid(LiquidOld if old else LiquidNew, "old" if old else "new")
