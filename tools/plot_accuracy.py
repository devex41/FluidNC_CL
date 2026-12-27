#!/usr/bin/env python3
"""График ошибки "задание - линейка" из лога serial (вывод $EE и $EG).

  python tools/plot_accuracy.py logs\\<файл>.log

Для каждой оси берётся последний полный блок "graph ... graph end" и сводка $EE перед ним.
Печатает число точек и сравнивает максимум графика с max_um; с matplotlib рядом с логом
сохраняет PNG: ошибка от времени и от положения.
"""
import argparse
import re
import sys

HEAD = re.compile(r"\[ENC:(\w) graph points=(\d+) window_ms=(\d+)\]")
ROW = re.compile(r"\bGR,(\w),(\d+),(-?\d+(?:\.\d+)?),(-?\d+)\s*$")
END = re.compile(r"\[ENC:(\w) graph end\]")
SUMMARY = re.compile(r"\[ENC:(\w) max_um=(-?\d+(?:\.\d+)?) ")


def read_graphs(lines):
    """{ось: {"points", "window_ms", "max_um", "rows": {номер: (мм, мкм)}}} - только завершённые блоки."""
    done, open_, summary = {}, {}, {}
    for line in lines:
        line = line.rstrip("\r\n")
        if m := SUMMARY.search(line):
            summary[m[1]] = float(m[2])
        elif m := HEAD.search(line):
            open_[m[1]] = {"points": int(m[2]), "window_ms": int(m[3]), "max_um": summary.get(m[1]), "rows": {}}
        elif (m := ROW.search(line)) and m[1] in open_:
            open_[m[1]]["rows"][int(m[2])] = (float(m[3]), int(m[4]))
        elif (m := END.search(line)) and m[1] in open_:
            done[m[1]] = open_.pop(m[1])
    return done


def describe(axis, g):
    rows = g["rows"]
    if not rows:
        return [f"--- ось {axis}: в блоке нет ни одной строки GR"]
    idx = sorted(rows)
    out = [f"--- ось {axis}: {len(rows)} точек из {g['points']}, окно {g['window_ms']} мс,"
           f" {g['points'] * g['window_ms'] / 1000:.1f} с"]
    if len(rows) != g["points"]:
        out.append("ВНИМАНИЕ: часть строк потеряна при передаче")
    worst = max(idx, key=lambda i: abs(rows[i][1]))
    mm, um = rows[worst]
    out.append(f"максимум на графике: {um} мкм при задании {mm:.3f} мм, {worst * g['window_ms'] / 1000:.2f} с")
    if g["max_um"] is None:
        out.append("сводки $EE перед графиком в логе нет")
    else:
        out.append(f"max_um в сводке: {g['max_um']:.1f}, разница по модулю {abs(abs(g['max_um']) - abs(um)):.1f} мкм")
    return out


def plot(axis, g, name):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    idx = sorted(g["rows"])
    t = [i * g["window_ms"] / 1000 for i in idx]
    mm = [g["rows"][i][0] for i in idx]
    um = [g["rows"][i][1] for i in idx]
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(12, 8))
    a1.plot(t, um, lw=0.8)
    a1.set_xlabel("время, с")
    a2.plot(mm, um, lw=0.6)
    a2.set_xlabel("задание, мм")
    for a in (a1, a2):
        a.set_ylabel("ошибка, мкм")
        a.grid(True, alpha=0.3)
    a1.set_title(f"ось {axis}: задание - линейка, худший опрос за {g['window_ms']} мс")
    fig.tight_layout()
    fig.savefig(name, dpi=120)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log")
    a = ap.parse_args()
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(errors="replace")
    with open(a.log, encoding="utf-8", errors="replace") as fh:
        graphs = read_graphs(fh)
    if not graphs:
        sys.exit("в логе нет полного блока graph ... graph end")
    for axis, g in sorted(graphs.items()):
        print("\n".join(describe(axis, g)))
        if not g["rows"]:
            continue
        try:
            name = f"{a.log}.graph_{axis}.png"
            plot(axis, g, name)
            print("график:", name)
        except ImportError:
            print("графика нет: не установлен matplotlib")


if __name__ == "__main__":
    main()
