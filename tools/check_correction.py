#!/usr/bin/env python3
"""Оценка коррекции по логу прогона tools/bench_correction.nc.

  python tools/check_correction.py logs\\<файл>.log

Для каждого прогона печатает сводку и состояние в остановках, для прогона both - критерий этапа 6 (docs/PROJECT.md,
раздел 6). С matplotlib сохраняет рядом с логом график ошибки каждого прогона. Код возврата 0 - критерий выполнен.
"""
import argparse
import re
import sys

from plot_accuracy import describe, plot, read_graphs

MARK = re.compile(r"\bBENCH (\w+)")
SUMMARY = re.compile(r"\[ENC:(\w) max_um=(-?[\d.]+) avg_um=(-?[\d.]+) ")
STATE = re.compile(r"\[ENC:(\w) corr=(\w+) .*?err_um=(-?[\d.]+) added=(\d+) skipped=(\d+) total_um=(-?[\d.]+) fault=(\w+)\]")
ALARM = re.compile(r"ALARM:\d+|\[MSG:ERR: .*")

NAMES = {
    "off": "без коррекции",
    "slow": "только медленная",
    "both": "обе (критерий)",
    "gain60": "обе, fast_gain 60",
    "reversal": "обе и reversal_um 30",
    "f200": "обе, 200 мм/мин",
}
MAX_UM, REST_UM, HUNT_UM, AVG_UM = 20.0, 2.0, 2.0, 5.0


def read_runs(lines):
    """Последний прогон с каждым именем: {имя: {"lines", "max", "avg", "states", "alarms"}}"""
    runs, run = {}, None
    for line in lines:
        if m := MARK.search(line):
            run = runs[m[1]] = {"lines": [], "max": None, "avg": None, "states": [], "alarms": []}
        if run is None:
            continue
        run["lines"].append(line)
        if m := SUMMARY.search(line):
            run["max"], run["avg"] = float(m[2]), float(m[3])
        elif m := STATE.search(line):
            run["states"].append({"corr": m[2], "err": float(m[3]), "steps": int(m[4]) + int(m[5]), "fault": m[7]})
        elif m := ALARM.search(line):
            run["alarms"].append(m[0])
    return runs


def rest(run):
    """(наибольшая ошибка в остановках, наибольшее её изменение за 0,5 с, поправочных шагов за это время), число остановок"""
    states = run["states"][1:]  # первое состояние - до начала замера
    pairs = list(zip(states[::2], states[1::2]))
    if not pairs:
        return None, 0
    return (
        max(max(abs(a["err"]), abs(b["err"])) for a, b in pairs),
        max(abs(a["err"] - b["err"]) for a, b in pairs),
        sum(b["steps"] - a["steps"] for a, b in pairs),
    ), len(pairs)


def verdict(run):
    """[(условие, выполнено, что получено)]"""
    r, stops = rest(run)
    ok = run["max"] is not None and r is not None
    return [
        ("прогон дошёл до конца, остановок 6", ok and stops == 6 and not run["alarms"], f"{stops}, тревоги: {run['alarms'] or 'нет'}"),
        ("коррекция работала", bool(run["states"]) and all(s["corr"] == "active" for s in run["states"]), ""),
        (f"max_um не больше {MAX_UM:.0f}", ok and abs(run["max"]) <= MAX_UM, f"{run['max']}"),
        (f"в остановке не больше {REST_UM:.0f} мкм", ok and r[0] <= REST_UM, f"{r and r[0]}"),
        ("нет рысканья в остановке", ok and r[1] <= HUNT_UM and r[2] == 0, f"изменение {r and r[1]} мкм, шагов {r and r[2]}"),
        (f"нет рысканья на ходу: avg_um не больше {AVG_UM:.0f}", ok and run["avg"] <= AVG_UM, f"{run['avg']}"),
    ]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log")
    a = ap.parse_args()
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(errors="replace")
    with open(a.log, encoding="utf-8", errors="replace") as fh:
        runs = read_runs(line.rstrip("\r\n") for line in fh)
    if not any(n in runs for n in NAMES):
        sys.exit("в логе нет прогонов bench_correction.nc (строк BENCH ...)")

    for name, title in NAMES.items():
        if name not in runs:
            print(f"{title:22} нет в логе")
            continue
        run = runs[name]
        r, _ = rest(run)
        text = "сводки нет" if run["max"] is None else f"max_um {run['max']:7.1f}  avg_um {run['avg']:6.1f}"
        # без коррекции остановки сравниваются с началом отсчёта после homing, а не с началом замера
        if r and name != "off":
            text += f"  в остановке {r[0]:.1f} мкм"
        print(f"{title:22} {text}")
        for alarm in run["alarms"]:
            print("   ", alarm)
        for axis, g in sorted(read_graphs(run["lines"]).items()):
            if len(g["rows"]) != g["points"]:
                print("   ", "\n    ".join(describe(axis, g)))
            if g["rows"]:
                try:
                    png = f"{a.log}.{name}_{axis}.png"
                    plot(axis, g, png)
                    print("    график:", png)
                except ImportError:
                    pass

    if "both" not in runs:
        sys.exit("\nпрогона both нет: критерий не проверен")
    print("\nКритерий, прогон both:")
    passed = True
    for text, ok, got in verdict(runs["both"]):
        passed = passed and ok
        print(f"  {'да ' if ok else 'НЕТ'} {text}" + (f": {got}" if got else ""))
    print("ПРОЙДЕН" if passed else "НЕ ПРОЙДЕН")
    sys.exit(0 if passed else 1)


if __name__ == "__main__":
    main()
