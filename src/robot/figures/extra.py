"""Thí nghiệm thêm cho báo cáo (không ghi vào results.json). Chạy từ src/robot: python figures/extra.py

Chỉ dùng seed tuning. Không dùng để chọn cấu hình của TN A hay TN B.
"""
import json
import sys
from collections import Counter
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.stdout.reconfigure(encoding="utf-8")

from robot_lab.experiments import PHASE_LOOKAHEADS, WIDTHS, phase_map  # noqa: E402
from robot_lab.solution import navigate, navigate_replan  # noqa: E402
from robot_lab.world import corridor_world, random_world, wrap  # noqa: E402

T = json.loads((ROOT / "results.json").read_text(encoding="utf-8"))["seeds"]["tuning"]


def show(title, ok):
    print(title)
    for W in WIDTHS:
        print(f"  W={W}", [ok.get((W, ld), 0) for ld in PHASE_LOOKAHEADS])


print("X1 · góc rẽ của 5 hành lang tuning (độ)")
for s in T:
    d = np.diff(corridor_world(s, 1.0).centerline, axis=0)
    print("  ", np.degrees(wrap(np.diff(np.arctan2(d[:, 1], d[:, 0])))).round().astype(int).tolist())

show("X2 · TN B ở v_ref 0,8 m/s (số lượt tới đích / 5)",
     Counter((r["width"], r["lookahead"]) for r in phase_map(T, v_ref=0.8) if r["success"]))

for name, deg in (("120-140", (120.0, 140.0)), ("30-50", (30.0, 50.0))):
    ok = Counter()
    for W in WIDTHS:
        for s in T:
            w = corridor_world(s, W, turn_deg=deg)
            path = w.centerline.copy()
            path[0], path[-1] = w.start[:2], w.goal
            for ld in PHASE_LOOKAHEADS:
                ok[(W, ld)] += navigate(w, path, ld, 0.6)["status"] == "goal"
    show(f"X3 · góc rẽ {name} độ, v_ref 0,6 m/s (số lượt tới đích / 5)", ok)

print("X4 · navigate_replan không nhiễu: đổi l_d và bán kính làm phồng")
for ld in (0.3, 0.6):
    for inf in (0.25, 0.30, 0.35):
        st = Counter(navigate_replan(random_world(s), ld, 0.6, inflate=inf, seed=s % 2 ** 32)["status"] for s in T)
        print(f"  l_d={ld} inflate={inf}: {dict(st)}")
print("X5 · navigate_replan không nhiễu, l_d 0,6: chu kỳ lập lại kế hoạch")
for ev in (0.5, 1.0, 2.0, 4.0):
    st = Counter(navigate_replan(random_world(s), 0.6, 0.6, replan_every=ev, seed=s % 2 ** 32)["status"] for s in T)
    print(f"  replan_every={ev}: {dict(st)}")
