#!/usr/bin/env python3
"""Тест check_correction.py на синтетическом логе: python tools/test_check_correction.py"""
import os
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from check_correction import read_runs, rest, verdict  # noqa: E402


def state(err, steps, corr="active"):
    return f"[ENC:X corr={corr} slow=on fast=on err_um={err} added={steps} skipped=7 total_um=-1.0 fault=none]"


def run(name, max_um=-15.6, avg_um=1.7, rest_err=1.0, late_steps=0, stops=6, corr="active", tail=()):
    out = [f"[MSG:INFO: BENCH {name}]", state(40.0, 0, corr), "[ENC:X measuring graph_points=2730]"]
    for i in range(stops):
        out += [state(rest_err, 100 * i, corr), "ok", state(rest_err, 100 * i + late_steps, corr)]
    out += [f"[ENC:X max_um={max_um} avg_um={avg_um} at_mm=1.0 cmd_mm=0.0 enc_mm=0.0 samples=9 time_s=1.0 max_gap_us=600]"]
    return out + ["[ENC:X graph points=2 window_ms=20]", "GR,X,0,0.000,0", "GR,X,1,1.000,-15", "[ENC:X graph end]", *tail]


def passed(lines):
    return all(ok for _, ok, _ in verdict(read_runs(lines)["both"]))


good = run("both")
r, stops = rest(read_runs(good)["both"])
assert stops == 6 and r == (1.0, 0.0, 0), (r, stops)
assert passed(good)
assert not passed(run("both", max_um=20.5))
assert not passed(run("both", rest_err=-2.5))
assert not passed(run("both", late_steps=1))
assert not passed(run("both", avg_um=6.0))
assert not passed(run("both", stops=5))
assert not passed(run("both", corr="paused"))
assert not passed(run("both", tail=["[MSG:ERR: Linear encoder X: correction stopped]", "ALARM:19"]))
assert not passed(["[MSG:INFO: BENCH both]", state(0.0, 0), "ALARM:19"])  # прогон оборван тревогой
assert passed(run("both", max_um=99.0) + good)  # берётся последний прогон

with tempfile.TemporaryDirectory() as d:
    for lines, code in ((run("off", max_um=-216.0) + good, 0), (run("both", max_um=30.0), 1), (["ok"], 1)):
        path = os.path.join(d, "a.log")
        with open(path, "w", encoding="utf-8") as fh:
            fh.write("\r\n".join(lines))
        p = subprocess.run([sys.executable, os.path.join(HERE, "check_correction.py"), path], capture_output=True, text=True,
                           encoding="utf-8", env={**os.environ, "PYTHONIOENCODING": "utf-8"})
        assert p.returncode == code, (p.returncode, p.stdout, p.stderr)

print("CHECK TESTS PASSED")
