#!/usr/bin/env python3
"""Тест plot_accuracy.py на синтетическом логе: python tools/test_plot_accuracy.py"""
import os
import subprocess
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from plot_accuracy import describe, read_graphs  # noqa: E402

LOG = [
    "ok",
    "[ENC:X max_um=99.0 avg_um=1.0 at_mm=0.000 cmd_mm=0.000 enc_mm=0.000 samples=1 time_s=0.0 max_gap_us=0]",
    "[ENC:X max_um=-220.4 avg_um=55.0 at_mm=9.500 cmd_mm=0.000 enc_mm=0.001 samples=100 time_s=0.1 max_gap_us=600]",
    "$EG",
    "[ENC:X graph points=4 window_ms=20]",
    "GR,X,0,0.000,0",
    "<Idle|MPos:0.000,0.000,0.000|FS:0,0>",
    "GR,X,1,5.000,-100",
    "GR,X,2,9.500,-220",
    "GR,X,3,-0.010,3",
    "[ENC:X graph end]",
    "[ENC:Y graph points=3 window_ms=10]",
    "GR,Y,0,0.000,0",
    "GR,Y,2,1.000,5",
    "[ENC:Y graph end]",
    "[ENC:Z graph points=2 window_ms=10]",  # оборванный блок не берётся
    "GR,Z,0,0.000,0",
]

g = read_graphs(line + "\r\n" for line in LOG)
assert sorted(g) == ["X", "Y"], g
assert g["X"]["rows"][3] == (-0.01, 3) and g["X"]["max_um"] == -220.4
x = "\n".join(describe("X", g["X"]))
assert "4 точек из 4" in x and "-220 мкм при задании 9.500 мм, 0.04 с" in x and "разница по модулю 0.4" in x, x
y = "\n".join(describe("Y", g["Y"]))
assert "потеряна" in y and "сводки $EE перед графиком в логе нет" in y, y

with tempfile.TemporaryDirectory() as d:
    path = os.path.join(d, "a.log")
    with open(path, "w", encoding="utf-8") as fh:
        fh.write("\n".join(LOG))
    script = os.path.join(os.path.dirname(os.path.abspath(__file__)), "plot_accuracy.py")
    r = subprocess.run([sys.executable, script, path], capture_output=True, text=True, encoding="utf-8",
                       env={**os.environ, "PYTHONIOENCODING": "utf-8"})
    assert r.returncode == 0, r.stderr
    if "matplotlib" not in r.stdout:
        assert os.path.getsize(path + ".graph_X.png") > 1000

print("PLOT TESTS PASSED")
