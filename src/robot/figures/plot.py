"""Vẽ bản đồ pha TN B từ results/phase.csv (cần matplotlib). Chạy từ src/robot: python figures/plot.py"""
import csv
from collections import defaultdict
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
ok = defaultdict(int)
with open(ROOT / "results" / "phase.csv", encoding="utf-8") as f:
    for r in csv.DictReader(f):
        if r["split"] == "tuning":
            ok[r["path_source"], float(r["width"]), float(r["lookahead"])] += int(r["success"])
Ws, Ls = (sorted({k[i] for k in ok}) for i in (1, 2))

fig, axes = plt.subplots(1, 2, figsize=(11, 4.8), sharey=True, layout="constrained")
for ax, src, title in zip(axes, ("centerline", "astar"), ("Bám tâm hành lang", "Bám đường A* (làm phồng 0,25 m)")):
    Z = np.array([[ok[src, W, L] for W in Ws] for L in Ls])
    im = ax.imshow(Z, origin="lower", cmap="Blues", vmin=0, vmax=5, aspect="auto", extent=(0.5, 1.7, 0.1, 1.5))
    for a, L in enumerate(Ls):
        for b, W in enumerate(Ws):
            ax.text(W, L, f"{Z[a, b]}/5", ha="center", va="center", fontsize=9, color="white" if Z[a, b] >= 3 else "#333")
    ax.set(title=title, xlabel="Bề rộng hành lang W (m)", xticks=Ws, yticks=Ls, xlim=(0.5, 1.7), ylim=(0.1, 1.5))
W = np.linspace(0.5, 1.7, 50)
axes[0].plot(W, (W - 0.4) / np.sin(np.radians(55)), color="#d1495b", lw=2,
             label=r"$l_d=(W-0{,}4)/\sin(\theta/2)$, $\theta=110°$")
fig.legend(loc="outside lower center", fontsize=9)
axes[0].set_ylabel("Khoảng nhìn trước $l_d$ (m)")
fig.colorbar(im, ax=axes, label="Số lượt tới đích / 5", ticks=range(6))
fig.suptitle("TN B · 5 seed tuning, v_ref = 0,6 m/s (mô phỏng)")
fig.savefig(Path(__file__).with_name("phase.png"), dpi=110)
