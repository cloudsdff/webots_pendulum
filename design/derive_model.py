#!/usr/bin/env python3
"""
任务03-A 一阶倒立摆：模型推导 + 两种控制器的参数设计

物理量符号
-----------
M   小车质量 (kg)
m   摆杆质量 (kg)
l   摆杆质心到转轴距离 (m)
I   摆杆绕质心转动惯量 (kg·m²)
b   小车与轨道的粘性阻尼 (N·s/m)
g   重力加速度 (m/s²)
u   作用在小车上的水平力 (N)

状态 x = [x, ẋ, θ, θ̇]，θ 为摆杆与竖直向上方向的夹角

非线性方程（拉格朗日法，标准 cart-pole）
----------------------------------------
  (M+m)ẍ + m l θ̈ cosθ - m l θ̇² sinθ + b ẋ = u
  (I + m l²) θ̈ + m l ẍ cosθ - m g l sinθ = 0

在 θ=0 附近线性化（sinθ≈θ, cosθ≈1, θ̇²≈0）
------------------------------------------
  A = [[0, 1,                     0,                     0],
       [0, -(I+ml²)b / D,  -(m²l²g)/D,               0],
       [0, 0,                     0,                     1],
       [0,  m l b / D,       (M+m)m g l / D,           0]]

  B = [[0],
       [(I+ml²)/D],
       [0],
       [m l / D]]

  其中 D = (M+m)(I+ml²) - (m l)²

本脚本做三件事：
  1) 打印 A、B 和开环特征值（说明为什么必须闭环）
  2) 解 LQR，给出反馈增益 K（四种状态都要反馈）
  3) 给出一套串级 PID 参数（内环摆角、外环小车位置），并做线性仿真对比
"""

import numpy as np
from scipy.linalg import eigvals
import control as ct

# ---------------- 物理参数（与 world 文件保持一致）----------------
M = 1.0        # 小车质量
m = 0.2        # 摆杆质量
L = 0.5        # 摆杆总长
l = L / 2.0    # 质心到转轴
I = m * L * L / 12.0   # 细杆绕质心
b = 0.05       # 粘性阻尼
g = 9.81

D = (M + m) * (I + m * l * l) - (m * l) ** 2

A = np.array([
    [0.0, 1.0, 0.0, 0.0],
    [0.0, -(I + m * l * l) * b / D, -(m * m * l * l * g) / D, 0.0],
    [0.0, 0.0, 0.0, 1.0],
    [0.0, m * l * b / D, (M + m) * m * g * l / D, 0.0],
])
B = np.array([[0.0],
              [(I + m * l * l) / D],
              [0.0],
              [m * l / D]])

print("=" * 68)
print("一阶倒立摆（cart-pole）线性化模型")
print("=" * 68)
print(f"物理参数: M={M} kg  m={m} kg  L={L} m  I={I:.5f} kg·m²  b={b} N·s/m")
print(f"中间量 D = (M+m)(I+ml²) - (ml)² = {D:.6f}")
print("\nA =")
for row in A:
    print("   ", "  ".join(f"{v:9.4f}" for v in row))
print("\nB =")
for row in B:
    print("   ", f"{row[0]:9.4f}")

ev = eigvals(A)
print("\n开环特征值：")
for e in ev:
    print(f"    {e.real:+.4f} {e.imag:+.4f}j")
if any(e.real > 0 for e in ev):
    print("→ 有正实部特征值：摆杆倒立是不稳定平衡点，必须闭环反馈，无法靠开环稳定")

# ---------------- LQR ----------------
print("\n" + "=" * 68)
print("方法一：LQR 全状态反馈")
print("=" * 68)
# 权重：位置和摆角都重要；摆角权重更大（倒了就没意义）
Q = np.diag([10.0, 1.0, 200.0, 10.0])
R = np.array([[0.5]])
K, S, E = ct.lqr(ct.ss(A, B, np.eye(4), np.zeros((4, 1))), Q, R)
K = np.asarray(K).reshape(-1)
print(f"Q = diag{[float(q) for q in np.diag(Q)]}")
print(f"R = {R[0,0]}")
print(f"LQR 增益 K = [{', '.join(f'{v:9.4f}' for v in K)}]")
print("控制律: u = -K·x = -(k1*x + k2*ẋ + k3*θ + k4*θ̇)")
print("\n闭环极点：")
Acl = A - B @ K.reshape(1, -1)
for e in eigvals(Acl):
    print(f"    {e.real:+.4f} {e.imag:+.4f}j")

# ---------------- 串级 PID ----------------
print("\n" + "=" * 68)
print("方法二：串级 PID（内环摆角 PD，外环小车位置 PI）")
print("=" * 68)
# 内环：摆角 PD → 加速度指令；外环：位置 PI → 摆角参考
# 参数用经验整定的起点，后面在 Webots 里微调
# u = -K x = -K0*x - K1*xdot - K2*theta - K3*thetadot
# 内环: u = -kp_in*theta - kd_in*thetadot + kp_in*theta_ref
#   => kp_in = K2, kd_in = K3
# 外环: kp_in*theta_ref = -K0*x - K1*xdot
#   => theta_ref = (-K0*x - K1*xdot)/kp_in
inner_kp = float(K[2])
inner_kd = float(K[3])
outer_kp = float(-K[0] / inner_kp)
outer_kd = float(-K[1] / inner_kp)
outer_ki = 0.02
print(f"内环（摆角 PD）: kp={inner_kp}, kd={inner_kd}")
print(f"外环（位置 PI）: kp={outer_kp}, ki={outer_ki}")
print("结构: 位置误差 → [PI] → 摆角参考 → [PD] → 力指令 → 小车")

# ---------------- 线性仿真对比 ----------------
print("\n" + "=" * 68)
print("线性模型下的响应对比（初始摆角 8°，目标位置 0）")
print("=" * 68)


def simulate_lqr(T=6.0, dt=0.002, theta0=np.deg2rad(8.0)):
    sys = ct.ss(A, B, np.eye(4), np.zeros((4, 1)))
    Kc = K.reshape(1, -1)
    t = np.arange(0, T, dt)
    x = np.array([0.0, 0.0, theta0, 0.0])
    log = []
    for tk in t:
        u = float(-(Kc @ x.reshape(-1, 1)).item())
        u = float(np.clip(u, -20, 20))
        xdot = A @ x + B.reshape(-1) * u
        x = x + xdot * dt
        log.append([tk, x[0], x[2], u])
        if abs(x[2]) > np.deg2rad(60):
            break
    return np.array(log)


def simulate_pid(T=6.0, dt=0.002, theta0=np.deg2rad(8.0)):
    t = np.arange(0, T, dt)
    x = np.array([0.0, 0.0, theta0, 0.0])
    integ = 0.0
    log = []
    for tk in t:
        pos_err = x[0] - 0.0          # 注意：外环符号与直觉相反（见文档说明）
        integ += pos_err * dt
        integ = max(min(integ, 2.0), -2.0)
        theta_ref = outer_kp * pos_err + outer_kd * x[1] + outer_ki * integ
        theta_ref = float(np.clip(theta_ref, -0.3, 0.3))
        e_theta = theta_ref - x[2]
        u = inner_kp * e_theta - inner_kd * x[3]
        u = float(np.clip(u, -20, 20))
        xdot = A @ x + B.reshape(-1) * u
        x = x + xdot * dt
        log.append([tk, x[0], x[2], u])
        if abs(x[2]) > np.deg2rad(60):
            break
    return np.array(log)


lqr_log = simulate_lqr()
pid_log = simulate_pid()

for name, log in (("LQR", lqr_log), ("PID", pid_log)):
    if len(log) < 5:
        print(f"  {name}: 仿真立刻发散")
        continue
    final_theta = np.rad2deg(log[-1, 2])
    final_pos = log[-1, 1]
    max_theta = np.rad2deg(np.max(np.abs(log[:, 2])))
    t_settle = None
    for i in range(len(log) - 1, 0, -1):
        if abs(np.rad2deg(log[i, 2])) > 1.0:
            t_settle = log[min(i + 1, len(log) - 1), 0]
            break
    print(f"  {name}: 结束时间 {log[-1,0]:.2f}s  末态摆角 {final_theta:+.3f}°  "
          f"末态位置 {final_pos:+.3f} m  最大摆角 {max_theta:.2f}°  "
          f"摆角回正 {t_settle if t_settle else 0:.2f}s")

# ---------------- 保存结果给文档用 ----------------
np.save("design/lqr_gain.npy", K)
np.save("design/AB.npy", {"A": A, "B": B}, allow_pickle=True)
print("\n增益已保存到 design/lqr_gain.npy")
print("=" * 68)
