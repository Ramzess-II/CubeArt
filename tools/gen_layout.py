"""
Строит таблицу LAYOUT для main/geometry.cpp из tools/led_map.json.

Ориентация датчика — какая ось MPU6050 смотрит из каждой грани — берётся
из led_map.json или из аргументов:
    python tools/gen_layout.py Право=+Y Зад=+X
Достаточно двух соседних граней, третья (если задана) проверяется.

Скрипт проверяет, что светодиоды каждой грани идут ровно по строкам
(обычным порядком или змейкой), и печатает таблицу; с --write вписывает
её в geometry.cpp и выставляет LED_SERPENTINE в config.h.
"""

import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
MAP_FILE = Path(sys.argv[sys.argv.index("--map") + 1]) if "--map" in sys.argv else ROOT / "tools" / "led_map.json"
GEOMETRY = ROOT / "main" / "geometry.cpp"
CONFIG = ROOT / "main" / "config.h"

# Нормали граней в осях развёртки: x — Перед, y — Право, z — Верх
PHYS = {"Верх": (0, 0, 1), "Низ": (0, 0, -1), "Перед": (1, 0, 0),
        "Зад": (-1, 0, 0), "Право": (0, 1, 0), "Лево": (0, -1, 0)}
AXES = {"+X": (1, 0, 0), "-X": (-1, 0, 0), "+Y": (0, 1, 0),
        "-Y": (0, -1, 0), "+Z": (0, 0, 1), "-Z": (0, 0, -1)}


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def neg(a):
    return tuple(-v for v in a)


def sub(a, b):
    return tuple(a[i] - b[i] for i in range(3))


def solve_rotation(orientation):
    """Матрица «развёртка → датчик» по двум (или более) граням."""
    known = {PHYS[f]: AXES[a] for f, a in orientation.items()}
    for v, w in list(known.items()):
        known.setdefault(neg(v), neg(w))
    # ищем две перпендикулярные известные оси
    pairs = [(a, b) for a in known for b in known if sum(a[i] * b[i] for i in range(3)) == 0]
    if not pairs:
        sys.exit("Нужны две соседние грани (не противоположные).")
    a, b = pairs[0]
    known.setdefault(cross(a, b), cross(known[a], known[b]))
    for v, w in list(known.items()):
        known.setdefault(neg(v), neg(w))

    def rot(v):
        return known[v]

    # проверка всех заданных граней
    for f, ax in orientation.items():
        got = rot(PHYS[f])
        if got != AXES[ax]:
            want = [k for k, v in AXES.items() if v == got][0]
            sys.exit(f"Противоречие: по остальным граням {f} должна смотреть в {want}, а указано {ax}. "
                     "Где-то перепутаны Лево и Право.")
    return rot


def main():
    args = [a for a in sys.argv[1:] if "=" in a]
    write = "--write" in sys.argv
    data = json.loads(MAP_FILE.read_text(encoding="utf-8"))
    orientation = dict(data.get("orientation", {}))
    for a in args:
        face, ax = a.split("=")
        orientation[face] = ax.upper()
    rot = solve_rotation(orientation)

    leds = {int(k): v for k, v in data["leds"].items()}
    if sorted(leds) != list(range(54)):
        sys.exit("Отмечены не все 54 светодиода.")

    rows = []
    serpentine = None
    for f in range(6):
        cells = [tuple(leds[f * 9 + k]["cell"]) for k in range(9)]
        normals = {tuple(leds[f * 9 + k]["normal"]) for k in range(9)}
        if len(normals) != 1:
            sys.exit(f"Светодиоды {f * 9}–{f * 9 + 8} лежат на разных гранях.")
        n = normals.pop()
        col = sub(cells[1], cells[0])
        # строка: обычный порядок — LED3 под LED0, змейка — LED3 под LED2
        row_plain = sub(cells[3], cells[0])
        row_snake = sub(cells[3], cells[2])
        ok = {}
        for name, row, sp in (("plain", row_plain, False), ("snake", row_snake, True)):
            good = True
            for k in range(9):
                r, c = k // 3, k % 3
                if sp and r % 2 == 1:
                    c = 2 - c
                want = tuple(n[i] + col[i] * (c - 1) + row[i] * (r - 1) for i in range(3))
                if want != cells[k]:
                    good = False
            ok[sp] = (good, row)
        choice = [sp for sp in (True, False) if ok[sp][0]]
        if not choice:
            sys.exit(f"Грань {f}: светодиоды идут не по строкам — нужна полная таблица.")
        sp = choice[0]
        if serpentine is None:
            serpentine = sp
        elif serpentine != sp:
            sys.exit("На разных гранях разный порядок (змейка/обычный) — нужна полная таблица.")
        rows.append((f, rot(n), rot(col), rot(ok[sp][1]), leds[f * 9]["face"]))

    def fmt(v):
        return "{" + ", ".join(f"{x:2d}" for x in v) + "}"

    names = {v: k for k, v in AXES.items()}
    lines = [f"    {{{fmt(n)}, {fmt(c)}, {fmt(r)}}},   // грань {f}: {names[n]} ({face})"
             for f, n, c, r, face in rows]
    table = "\n".join(lines)
    print(f"LED_SERPENTINE = {int(serpentine)}")
    print(table)

    if write:
        g = GEOMETRY.read_text(encoding="utf-8")
        g2 = re.sub(r"(const FaceLayout LAYOUT\[FACES_COUNT\] = \{\n).*?(\n\};)",
                    lambda m: m.group(1) + table + m.group(2), g, flags=re.S)
        GEOMETRY.write_text(g2, encoding="utf-8")
        c = CONFIG.read_text(encoding="utf-8")
        c = re.sub(r"(#define LED_SERPENTINE\s+)\d", lambda m: m.group(1) + str(int(serpentine)), c)
        CONFIG.write_text(c, encoding="utf-8")
        print("Записано в geometry.cpp и config.h")


if __name__ == "__main__":
    main()
