"""
Разметка светодиодов куба на объёмном 3D-кубе. Куб к компьютеру не подключается.

Куб прошит тестовой прошивкой (LED_MAP_TEST 1 в main/config.h) и работает от батареи:
после трёх белых вспышек светодиоды 0…53 загораются по одному раз в секунду.
Цвет показывает девятку (0–8 красные, 9–17 зелёные, …), уже показанные горят тускло.

Здесь щёлкайте клетки 3D-куба в том порядке, в каком они загораются:
номер ставится сам (первый щелчок — №0, второй — №1 …).

Держите настоящий куб так же, как нарисованный: грань «Перед» к себе, «Верх» сверху.

Ориентация датчика: короткое нажатие кнопки на кубе — весь куб светится цветом
той грани, что сейчас сверху. Поставьте вверх по очереди каждую грань и выберите
этот цвет в списке под кубом.

Запуск:  python tools/led_mapper.py
Управление:
  перетаскивание мышью  — вращать куб
  щелчок                — поставить в клетку следующий номер
  правый щелчок         — очистить клетку
  колесо                — масштаб
  Ctrl+Z                — отменить последнюю отметку
Результат сохраняется после каждого действия: tools/led_map.json.
"""

import json
import math
import tkinter as tk
from pathlib import Path
from tkinter import messagebox

TOTAL_LEDS = 54
MAP_FILE = Path(__file__).with_name("led_map.json")

# Грани: имя, нормаль, «вправо» и «вниз» (если смотреть на грань снаружи,
# Верх — со стороны Зада, Низ — со стороны Переда). Оси: x — Перед, y — Право, z — Верх.
FACES = [
    ("Верх", (0, 0, 1), (0, 1, 0), (1, 0, 0)),
    ("Лево", (0, -1, 0), (1, 0, 0), (0, 0, -1)),
    ("Перед", (1, 0, 0), (0, 1, 0), (0, 0, -1)),
    ("Право", (0, 1, 0), (-1, 0, 0), (0, 0, -1)),
    ("Зад", (-1, 0, 0), (0, -1, 0), (0, 0, -1)),
    ("Низ", (0, 0, -1), (0, 1, 0), (-1, 0, 0)),
]

# Цвета девяток — как на кубе
GROUPS = [("красный", "#ff3030"), ("зелёный", "#30d040"), ("синий", "#3060ff"),
          ("жёлтый", "#ffc800"), ("розовый", "#ff30a0"), ("голубой", "#30d8ff")]

# Цвета этапа «Ориентация» → ось датчика
AXIS_CHOICES = [("—", None, "#2a2a2a"),
                ("красный", "+X", "#ff3030"), ("голубой", "-X", "#30d8ff"),
                ("зелёный", "+Y", "#30d040"), ("розовый", "-Y", "#ff30a0"),
                ("синий", "+Z", "#3060ff"), ("жёлтый", "-Z", "#ffc800")]

W, H = 760, 560


def add(a, b, k=1.0):
    return tuple(a[i] + b[i] * k for i in range(3))


def cell_coords(face, row, col):
    """Кубик (x, y, z) ∈ {-1,0,1}³."""
    _, n, right, down = FACES[face]
    return tuple(n[i] + right[i] * (col - 1) + down[i] * (row - 1) for i in range(3))


def dim_hex(color, k=0.35):
    r, g, b = (int(color[i:i + 2], 16) for i in (1, 3, 5))
    return "#%02x%02x%02x" % (int(r * k), int(g * k), int(b * k))


def mat_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def rot_x(t):
    c, s = math.cos(t), math.sin(t)
    return [[1, 0, 0], [0, c, -s], [0, s, c]]


def rot_y(t):
    c, s = math.cos(t), math.sin(t)
    return [[c, 0, s], [0, 1, 0], [-s, 0, c]]


def point_in_poly(x, y, poly):
    inside = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            inside = not inside
    return inside


# Мир → экран: экранные оси x вправо, y вверх, z на зрителя.
# Базовый поворот: Перед (x) смотрит на зрителя, Право (y) вправо, Верх (z) вверх.
BASE = [[0, 1, 0], [0, 0, 1], [1, 0, 0]]


class App:
    def __init__(self, root):
        self.root = root
        self.assign = {}          # (face, row, col) -> led
        self.history = []         # для Ctrl+Z
        self.axis = {}            # имя грани -> индекс в AXIS_CHOICES
        self.load()

        self.view = mat_mul(mat_mul(rot_x(0.5), rot_y(-0.6)), BASE)
        self.scale = 95
        self.drag_from = None
        self.dragged = False
        self.polys = []           # (screen poly, key) видимых клеток, сверху — последние

        root.title("Разметка светодиодов куба")
        top = tk.Frame(root)
        top.pack(fill="x", padx=16, pady=(14, 0))
        self.swatch = tk.Label(top, text="   ", width=3)
        self.swatch.pack(side="left", padx=(0, 10))
        self.status = tk.Label(top, text="", font=("Segoe UI", 18, "bold"))
        self.status.pack(side="left")
        self.progress = tk.Label(top, text="", font=("Segoe UI", 12))
        self.progress.pack(side="right")

        self.canvas = tk.Canvas(root, width=W, height=H, bg="#1e1e1e", highlightthickness=0)
        self.canvas.pack(padx=16, pady=8)
        self.canvas.bind("<ButtonPress-1>", self.on_press)
        self.canvas.bind("<B1-Motion>", self.on_drag)
        self.canvas.bind("<ButtonRelease-1>", self.on_release)
        self.canvas.bind("<Button-3>", self.on_right_click)
        self.canvas.bind("<MouseWheel>", self.on_wheel)

        views = tk.Frame(root)
        views.pack(pady=(0, 6))
        tk.Label(views, text="Вид:").pack(side="left")
        for label, rx, ry in [("Перед", 0.5, -0.6), ("Право", 0.5, -2.2), ("Зад", 0.5, 2.5),
                              ("Лево", 0.5, 0.9), ("Снизу", -1.0, -0.6)]:
            tk.Button(views, text=label, command=lambda a=rx, b=ry: self.set_view(a, b)).pack(side="left", padx=2)

        # Ориентация: какой цвет показывает куб, когда эта грань сверху
        orient = tk.LabelFrame(root, text=" Ориентация: цвет куба, когда эта грань сверху (этап по кнопке) ")
        orient.pack(fill="x", padx=16, pady=(0, 8))
        self.axis_vars = {}
        self.axis_swatches = {}
        names = [c[0] for c in AXIS_CHOICES]
        for name, *_ in FACES:
            cell = tk.Frame(orient)
            cell.pack(side="left", padx=8, pady=6)
            tk.Label(cell, text=name, font=("Segoe UI", 10, "bold")).pack()
            var = tk.StringVar(value=names[self.axis.get(name, 0)])
            menu = tk.OptionMenu(cell, var, *names, command=lambda _v, n=name: self.on_axis(n))
            menu.config(width=8)
            menu.pack()
            sw = tk.Label(cell, text="", width=10, height=1)
            sw.pack(pady=(2, 0))
            self.axis_vars[name] = var
            self.axis_swatches[name] = sw

        bar = tk.Frame(root)
        bar.pack(fill="x", padx=16, pady=(0, 6))
        tk.Button(bar, text="Отменить (Ctrl+Z)", command=self.undo).pack(side="left")
        tk.Button(bar, text="Очистить всё", command=self.clear_all).pack(side="right")
        tk.Label(root, text="Тяните мышью — вращать.  Щелчок — следующий номер.  "
                            "Правый щелчок — очистить.  Колесо — масштаб.",
                 fg="#666").pack(pady=(0, 10))

        root.bind("<Control-z>", lambda e: self.undo())
        root.bind("<Control-Z>", lambda e: self.undo())
        self.draw()

    # ------------------------------------------------------------ 3D
    def set_view(self, rx, ry):
        self.view = mat_mul(mat_mul(rot_x(rx), rot_y(ry)), BASE)
        self.draw()

    def to_screen(self, p):
        v = [sum(self.view[i][k] * p[k] for k in range(3)) for i in range(3)]
        k = 6.0 / (6.0 - v[2] * 0.6)          # лёгкая перспектива
        return W / 2 + v[0] * self.scale * k, H / 2 - v[1] * self.scale * k, v[2]

    def view_dir(self, n):
        return sum(self.view[2][k] * n[k] for k in range(3))

    # ------------------------------------------------------------ отрисовка
    def next_led(self):
        used = set(self.assign.values())
        return next((i for i in range(TOTAL_LEDS) if i not in used), None)

    def draw(self):
        c = self.canvas
        c.delete("all")
        self.polys = []
        nxt = self.next_led()
        last = self.history[-1][1] if self.history else None

        faces = sorted(range(6), key=lambda f: self.view_dir(FACES[f][1]))
        for face in faces:
            name, n, right, down = FACES[face]
            facing = self.view_dir(n)
            if facing <= 0.02:
                continue
            for row in range(3):
                for col in range(3):
                    key = (face, row, col)
                    cell = cell_coords(face, row, col)
                    center = add(cell, n, 0.5)
                    corners = [add(add(center, right, sx * 0.46), down, sy * 0.46)
                               for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
                    pts = [self.to_screen(p)[:2] for p in corners]
                    led = self.assign.get(key)
                    if led is None:
                        fill = "#333"
                    else:
                        color = GROUPS[led // 9][1]
                        fill = color if led == last else dim_hex(color)
                    c.create_polygon(*[v for p in pts for v in p], fill=fill, outline="#111", width=2)
                    cx, cy, _ = self.to_screen(center)
                    if led is not None:
                        c.create_text(cx, cy, text=str(led), fill="#000" if led == last else "#fff",
                                      font=("Segoe UI", max(9, int(self.scale * 0.17 * facing ** 0.5)), "bold"))
                    elif row == 1 and col == 1:
                        c.create_text(cx, cy, text=name, fill="#888",
                                      font=("Segoe UI", max(8, int(self.scale * 0.11 * facing ** 0.5))))
                    self.polys.append((pts, key))

        if nxt is None:
            self.status.config(text="Все 54 отмечены")
            self.swatch.config(bg=self.root.cget("bg"))
        else:
            gname, gcolor = GROUPS[nxt // 9]
            self.status.config(text=f"Следующий: №{nxt}  ({gname}, {nxt % 9 + 1}-й в девятке)")
            self.swatch.config(bg=gcolor)
        self.progress.config(text=f"Отмечено {len(self.assign)} из {TOTAL_LEDS}")
        for name, sw in self.axis_swatches.items():
            sw.config(bg=AXIS_CHOICES[self.axis.get(name, 0)][2])

    def cell_at(self, x, y):
        for pts, key in reversed(self.polys):     # ближние нарисованы последними
            if point_in_poly(x, y, pts):
                return key
        return None

    # ------------------------------------------------------------ мышь
    def on_press(self, e):
        self.drag_from = (e.x, e.y)
        self.dragged = False

    def on_drag(self, e):
        if self.drag_from is None:
            return
        dx, dy = e.x - self.drag_from[0], e.y - self.drag_from[1]
        if not self.dragged and abs(dx) + abs(dy) < 5:
            return
        self.dragged = True
        self.view = mat_mul(mat_mul(rot_x(dy * 0.01), rot_y(dx * 0.01)), self.view)
        self.drag_from = (e.x, e.y)
        self.draw()

    def on_release(self, e):
        if not self.dragged:
            self.mark(e.x, e.y)
        self.drag_from = None

    def on_wheel(self, e):
        self.scale = max(50, min(160, self.scale * (1.1 if e.delta > 0 else 1 / 1.1)))
        self.draw()

    # ------------------------------------------------------------ действия
    def mark(self, x, y):
        key = self.cell_at(x, y)
        led = self.next_led()
        if key is None or led is None:
            return
        self.history.append((key, led, self.assign.get(key)))
        self.assign[key] = led
        self.save()
        self.draw()

    def on_right_click(self, e):
        key = self.cell_at(e.x, e.y)
        if key in self.assign:
            del self.assign[key]
            self.history = [h for h in self.history if h[0] != key]
            self.save()
            self.draw()

    def undo(self):
        if not self.history:
            return
        key, _led, prev = self.history.pop()
        if prev is None:
            self.assign.pop(key, None)
        else:
            self.assign[key] = prev
        self.save()
        self.draw()

    def on_axis(self, name):
        names = [c[0] for c in AXIS_CHOICES]
        self.axis[name] = names.index(self.axis_vars[name].get())
        self.save()
        self.draw()

    def clear_all(self):
        if messagebox.askyesno("Очистить", "Стереть все отметки?"):
            self.assign.clear()
            self.history.clear()
            self.save()
            self.draw()

    # ------------------------------------------------------------ файл
    def load(self):
        if not MAP_FILE.exists():
            return
        data = json.loads(MAP_FILE.read_text(encoding="utf-8"))
        names = [f[0] for f in FACES]
        for led, info in data.get("leds", {}).items():
            if info.get("face") in names:
                self.assign[(names.index(info["face"]), info["row"], info["col"])] = int(led)
        axes = [c[1] for c in AXIS_CHOICES]
        for name, ax in data.get("orientation", {}).items():
            if ax in axes:
                self.axis[name] = axes.index(ax)

    def save(self):
        leds = {}
        for (face, row, col), led in sorted(self.assign.items(), key=lambda kv: kv[1]):
            leds[str(led)] = {
                "face": FACES[face][0],
                "row": row,
                "col": col,
                "normal": list(FACES[face][1]),
                "cell": list(cell_coords(face, row, col)),
            }
        orientation = {name: AXIS_CHOICES[i][1] for name, i in self.axis.items() if AXIS_CHOICES[i][1]}
        data = {
            "note": "Оси: x — Перед, y — Право, z — Верх. "
                    "orientation: какая ось датчика смотрит из грани.",
            "orientation": orientation,
            "leds": leds,
        }
        MAP_FILE.write_text(json.dumps(data, ensure_ascii=False, indent=1), encoding="utf-8")


def main():
    root = tk.Tk()
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()
