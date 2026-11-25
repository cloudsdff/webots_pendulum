#!/usr/bin/env python3
"""任务03 参数摄动对比图"""
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

RES = r"D:\stm32\webots_pendulum\results"
FIG = r"D:\stm32\webots_pendulum\docs\figures"
os.makedirs(FIG, exist_ok=True)

CASES = [
    ("lqi_step",              "标称 m=0.20 L=0.50", "#2E86DE"),
    ("lqi_perturb_mass_low",  "质量 −30%",           "#27AE60"),
    ("lqi_perturb_mass_high", "质量 +30%",           "#8E44AD"),
    ("lqi_perturb_len_short", "长度 −20%",           "#E67E22"),
    ("lqi_perturb_len_long",  "长度 +20%",           "#C0392B"),
]

fig, axes = plt.subplots(2, 1, figsize=(9, 7.5), sharex=True)

rows = []
for fname, label, color in CASES:
    p = os.path.join(RES, fname + ".csv")
    if not os.path.exists(p):
        continue
    d = np.genfromtxt(p, delimiter=",", names=True)
    th = np.rad2deg(d["theta"])
    axes[0].plot(d["t"], d["x"], color=color, lw=1.7, label=label)
    axes[1].plot(d["t"], th, color=color, lw=1.5, label=label)

    out = np.where(np.abs(d["x"] - 0.5) > 0.05)[0]
    settle = d["t"][out[-1]] if len(out) else 0.0
    over = max(0.0, (np.max(d["x"]) - 0.5) / 0.5 * 100)
    rows.append((label, d["x"][-1], over, settle, np.max(np.abs(th))))

axes[0].axhline(0.5, color="gray", ls="--", lw=1, label="目标 0.5 m")
axes[0].set_ylabel("小车位置 x (m)")
axes[0].legend(loc="lower right", fontsize=9, ncol=2)
axes[1].axhline(0, color="gray", ls="--", lw=1)
axes[1].set_ylabel("摆角 θ (°)")
axes[1].set_xlabel("时间 t (s)")
axes[1].legend(loc="lower right", fontsize=9, ncol=2)
for ax in axes:
    ax.grid(True, alpha=0.3)

fig.suptitle("参数摄动下的鲁棒性（LQI 控制器，增益不重调）", fontsize=13)
out = os.path.join(FIG, "fig_perturb.png")
fig.tight_layout()
fig.savefig(out, dpi=130)
plt.close(fig)
print("已生成", out)
print()
print("| 场景 | 末态 x | 超调 | 稳定时间 | 最大摆角 |")
print("|---|---|---|---|---|")
for label, xf, over, settle, thmax in rows:
    print(f"| {label} | {xf:+.3f} m | {over:.1f}% | {settle:.2f} s | {thmax:.1f}° |")
