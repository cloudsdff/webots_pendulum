# 任务03-A · Webots 一阶倒立摆

> 在 Webots 中完成一阶倒立摆小车的建模与控制，实现并对比 **LQI 全状态反馈** 与 **串级 PID** 两种算法，
> 给出阶跃、脉冲扰动、参数摄动三组实验数据。

---

## 快速开始

```powershell
# 用图形界面运行（可看动画）
& "D:\Webots\Webots\msys64\mingw64\bin\webots.exe" worlds\cart_pole.wbt

# 无头运行（自动跑完 12 秒并输出 CSV）
.\tools\run_sim.ps1 -Controller lqr_controller -Scenario step -Target 0.5

# 参数摄动（4 个变体）
.\tools\run_perturb.ps1 -Controller lqr_controller

# 生成对比图
python tools\plot_results.py
python tools\plot_perturb.py
```

**环境要求**：Webots R2025a、Python 3.12 + numpy + matplotlib
（Webots 的 Python 控制器库：把 `$WEBOTS_HOME/lib/controller/python` 加进 `PYTHONPATH`）

---

## 实测结果

| 指标 | LQI | 串级 PID |
|---|---|---|
| 阶跃稳态误差 | **16.7 mm** | 61.0 mm |
| 阶跃超调 | **22.0%** | 65.7% |
| 稳定时间（±5 cm） | **6.87 s** | >12 s |
| 脉冲扰动后位置偏差 | **0.16 m** | 0.67 m |
| 参数摄动（±30% 质量 / ±20% 长度） | **全部稳定** | — |

![阶跃响应](docs/figures/fig_step.png)

---

## 工程结构

```
webots_pendulum/
├── worlds/
│   ├── cart_pole.wbt             主世界（小车 + 摆杆 + 地面）
│   └── perturb_*.wbt             4 个参数摄动变体
├── controllers/
│   ├── lqr_controller/           LQI 全状态反馈（主控制器）
│   ├── pid_controller/           串级 PID
│   └── diag/ probe/ ...          调试用的最小控制器
├── design/
│   ├── derive_model.py           模型推导 + 开环特征值
│   └── design_lqi.py             Q/R → LQR 增益
├── tools/
│   ├── run_sim.ps1               一键跑仿真
│   ├── run_perturb.ps1           参数摄动批量跑
│   ├── gen_perturb.py            生成摄动 world
│   ├── plot_results.py           对比图
│   └── plot_perturb.py           鲁棒性图
├── results/                      CSV 数据
└── docs/
    ├── 01-模型与参数.md           物理参数、方程、线性化、控制框图
    ├── 02-控制算法对比.md         两种算法的实现、整定、对比、选型理由
    ├── 03-实验与数据.md           三组实验的数据与观察
    └── figures/                  全部图表
```

---

## 关键设计决策

### 1. 力直接作用在车体上（`addForce`），不用轮子力矩

Webots 的 `RotationalMotor` 在 `setPosition(INFINITY)` 下**不会**进入力矩控制模式，
`setTorque()` 几乎不产生牵引力（实测 τ=0.3 N·m 作用 1 秒，小车只走 0.0146 m，理论应走 5 m 级）。

改用 Supervisor 的 `addForce()` 直接作用在车体质心，u 就完全等于模型里的水平力。

### 2. 选 LQI 而不是纯 LQR

纯 LQR 有稳态误差（目标 0.5 m 只走到 0.049 m），因为轮子滚动阻力这类未建模阻尼
会形成一个"位置偏差 + 摆杆小倾角"的平衡点。增广一个积分状态后稳态误差降到 16.7 mm。

### 3. 加参考滤波

倒立摆是非最小相位系统（车要先往反方向退才能把杆带过去），目标阶跃直接给进去超调 52%。
加一阶滤波（τ=1.2 s）后降到 22%，代价是稳定时间从 5.7 s 增到 6.9 s。

---

## 建模要点（容易错的地方）

```
(M+m)ẍ + m l θ̈ cosθ − m l θ̇² sinθ + bẋ = u
(I+ml²)θ̈ + m l ẍ cosθ − m g l sinθ = 0
```

线性化后：

```
B[3] = −ml/D    ← 负号！意思是"推车往右、杆往左倒"
```

**这个符号写反会导致解出来的 LQR 是正反馈，仿真直接发散。** 我第一版就写错了，排查了很久。

---

## 文档索引

| 文档 | 内容 |
|---|---|
| [00-开发日志](docs/00-开发日志.md) | 12 个问题的现象、定位过程、根因、修法、验证 |
| [01-模型与参数](docs/01-模型与参数.md) | 物理参数表、非线性方程、线性化推导、A/B 矩阵、控制框图 |
| [02-控制算法对比](docs/02-控制算法对比.md) | LQI 与串级 PID 的实现、整定过程、实测对比、选型理由 |
| [03-实验与数据](docs/03-实验与数据.md) | 阶跃/脉冲/参数摄动三组实验、9 个踩过的坑 |

---

## 提交物

- ✅ Git 仓库（完整 commit 记录）
- ✅ Webots world 文件（`worlds/cart_pole.wbt`）
- ✅ 控制代码（LQI + 串级 PID 两套）
- ✅ 开发文档（3 篇 + 图表）
- ✅ 录屏：[demo-webots-pendulum.mp4](https://github.com/cloudsdff/webots_pendulum/releases/download/v1.0/demo-webots-pendulum.mp4)（27 秒，1080p，含字幕）
