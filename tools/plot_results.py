#!/usr/bin/env python3
"""
任务03-A 数据绘图：把 LQR 与 PID 的 CSV 结果画成对比图

用法：
    python tools/plot_results.py            # 画全部已有结果
    python tools/plot_results.py step       # 只画 step 场景

输出到 docs/figures/：
    fig_step.png        阶跃响应对比
    fig_impulse.png     脉冲扰动对比
    fig_compare.png     两种算法的多指标柱状对比
"""

import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

# 中文字体
plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
RES = os.path.join(ROOT, "results")
FIG = os.path.join(ROOT, "docs", "figures")
os.makedirs(FIG, exist_ok=True)

COLORS = {"lqi": "#2E86DE", "pid": "#EE5A24"}
LABELS = {"lqi": "LQI 全状态反馈（含积分）", "pid": "串级 PID"}


def load(name):
    path = os.path.join(RES, name)
    if not os.path.exists(path):
        return None
    data = np.genfromtxt(path, delimiter=",", names=True)
    return data if data.size else None


def metrics(d, target=0.5):
    """计算性能指标：稳定时间、超调、稳态误差、RMS 摆角"""
    if d is None or len(d) < 10:
        return None
    t, x, th = d["t"], d["x"], np.rad2deg(d["theta"])

    # 摆角稳定时间：最后一次超出 ±2° 之后的时间
    out = np.where(np.abs(th) > 2.0)[0]
    t_settle = t[out[-1]] - t[0] if len(out) else 0.0

    # 位置超调（相对目标）
    if abs(target) > 1e-6:
        over = max(0.0, (np.max(np.abs(x)) - abs(target)) / abs(target) * 100.0)
    else:
        over = 0.0

    # 末段（最后 10%）稳态误差
    tail = x[int(len(x) * 0.9):]
    ss_err = float(np.mean(np.abs(tail - target))) if len(tail) else float("nan")

    return {
        "t_settle": t_settle,
        "overshoot": over,
        "ss_err": ss_err,
        "rms_theta": float(np.sqrt(np.mean(th ** 2))),
        "max_theta": float(np.max(np.abs(th))),
        "final_theta": float(th[-1]),
    }


def plot_scenario(scenario, target=0.5, fname=None):
    fig, axes = plt.subplots(3, 1, figsize=(9, 9), sharex=True)
    any_data = False

    for algo in ("lqi", "pid"):
        d = load(f"{algo}_{scenario}.csv")
        if d is None:
            continue
        any_data = True
        axes[0].plot(d["t"], d["x"], color=COLORS[algo], label=LABELS[algo], lw=1.8)
        axes[1].plot(d["t"], np.rad2deg(d["theta"]), color=COLORS[algo], label=LABELS[algo], lw=1.8)
        axes[2].plot(d["t"], d["u"], color=COLORS[algo], label=LABELS[algo], lw=1.4)

    if not any_data:
        plt.close(fig)
        return None

    axes[0].axhline(target, color="gray", ls="--", lw=1, label=f"目标 {target} m")
    axes[0].set_ylabel("小车位置 x (m)")
    axes[1].axhline(0, color="gray", ls="--", lw=1)
    axes[1].set_ylabel("摆角 θ (°)")
    axes[2].set_ylabel("控制力 u (N)")
    axes[2].set_xlabel("时间 t (s)")

    titles = {"step": "阶跃响应（目标位置突变）",
              "impulse": "脉冲扰动（对摆杆施加冲量）",
              "initial": "初始偏角恢复"}
    fig.suptitle(titles.get(scenario, scenario), fontsize=13)

    for ax in axes:
        ax.grid(True, alpha=0.3)
        ax.legend(loc="best", fontsize=9)

    out = os.path.join(FIG, fname or f"fig_{scenario}.png")
    fig.tight_layout()
    fig.savefig(out, dpi=130)
    plt.close(fig)
    print("  已生成", out)
    return out


def plot_compare():
    rows = []
    for algo in ("lqi", "pid"):
        d = load(f"{algo}_step.csv")
        m = metrics(d)
        if m:
            rows.append((algo, m))
    if len(rows) < 2:
        return

    keys = [("t_settle", "稳定时间 (s)"), ("overshoot", "超调 (%)"),
            ("ss_err", "稳态误差 (m)"), ("rms_theta", "摆角 RMS (°)")]
    fig, axes = plt.subplots(1, 4, figsize=(14, 4))
    for ax, (key, title) in zip(axes, keys):
        vals = [r[1][key] for r in rows]
        names = [LABELS[r[0]] for r in rows]
        bars = ax.bar(names, vals, color=[COLORS[r[0]] for r in rows])
        ax.set_title(title, fontsize=11)
        ax.grid(True, axis="y", alpha=0.3)
        for b, v in zip(bars, vals):
            ax.text(b.get_x() + b.get_width() / 2, v, f"{v:.2f}",
                    ha="center", va="bottom", fontsize=9)
        ax.tick_params(axis="x", labelsize=8)

    fig.suptitle("LQR 与串级 PID 性能对比（阶跃场景）", fontsize=13)
    out = os.path.join(FIG, "fig_compare.png")
    fig.tight_layout()
    fig.savefig(out, dpi=130)
    plt.close(fig)
    print("  已生成", out)


def main():
    only = sys.argv[1] if len(sys.argv) > 1 else None
    scenarios = ["step", "impulse", "initial"]
    if only:
        scenarios = [only]

    print("生成对比图：")
    for s in scenarios:
        plot_scenario(s)
    if not only or only == "step":
        plot_compare()

    print("\n性能指标（阶跃场景）：")
    for algo in ("lqi", "pid"):
        m = metrics(load(f"{algo}_step.csv"))
        if m:
            print(f"  {LABELS[algo]:16s} 稳定 {m['t_settle']:.2f}s  "
                  f"超调 {m['overshoot']:.1f}%  稳态误差 {m['ss_err']*1000:.1f}mm  "
                  f"摆角RMS {m['rms_theta']:.2f}°")


if __name__ == "__main__":
    main()
