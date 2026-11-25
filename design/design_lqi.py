import numpy as np
import control as ct

M, m, L = 1.0, 0.2, 0.5
l = L / 2
I = m * L * L / 12
b = 0.05
g = 9.81
D = (M + m) * (I + m * l * l) - (m * l) ** 2

A = np.array([
    [0.0, 1.0, 0.0, 0.0],
    [0.0, -(I + m * l * l) * b / D, -(m * m * l * l * g) / D, 0.0],
    [0.0, 0.0, 0.0, 1.0],
    [0.0, m * l * b / D, (M + m) * m * g * l / D, 0.0],
])
B = np.array([[0.0], [(I + m * l * l) / D], [0.0], [-m * l / D]])

# ---- 增广状态：[x, ẋ, θ, θ̇, ξ]，ξ = ∫(x - x_ref) ----
# 目的：消掉稳态误差（轮子滚动阻力等未建模阻尼会让纯 LQR 停在偏一点的位置）
A_aug = np.zeros((5, 5))
A_aug[:4, :4] = A
A_aug[4, 0] = 1.0          # ξ̇ = x - x_ref
B_aug = np.zeros((5, 1))
B_aug[:4, 0] = B.reshape(-1)

Q = np.diag([10.0, 1.0, 200.0, 10.0, 80.0])
R = np.array([[0.5]])

K_aug, _, _ = ct.lqr(ct.ss(A_aug, B_aug, np.eye(5), np.zeros((5, 1))), Q, R)
K_aug = np.asarray(K_aug).reshape(-1)

print("LQI 增益（5 个状态：x, ẋ, θ, θ̇, ∫e）")
for i, name in enumerate(["k_x", "k_v", "k_theta", "k_omega", "k_int"]):
    print(f"  {name:>8s} = {K_aug[i]:+.4f}")

ev = np.linalg.eigvals(A_aug - B_aug @ K_aug.reshape(1, -1))
print("\n闭环极点：")
for e in ev:
    print(f"  {e.real:+.3f} {e.imag:+.3f}j")

# 带积分的线性仿真（含真实状态 x 的稳态误差模拟）
dt = 0.002
x = np.array([0.0, 0.0, np.deg2rad(2.0), 0.0])
xi = 0.0
target = 0.5
log = []
for step in range(int(12.0 / dt)):
    if step * dt > 2.0:      # 2 秒时阶跃
        tgt = target
    else:
        tgt = 0.0
    err = x[0] - tgt
    xi += err * dt
    xi = np.clip(xi, -2, 2)
    u = float(np.clip(-(K_aug[0] * err + K_aug[1] * x[1] + K_aug[2] * x[2]
                        + K_aug[3] * x[3] + K_aug[4] * xi), -12, 12))
    # 加一点"未建模的滚动阻力"，模拟真实轮子
    drag = 0.6 * np.sign(x[1]) if abs(x[1]) > 1e-4 else 0.0
    x = x + ((A @ x) + B.reshape(-1) * u) * dt
    x[1] -= drag * dt
    log.append((step * dt, x[0], np.rad2deg(x[2]), u))

log = np.array(log)
print(f"\n线性仿真（含滚动阻力 0.6 N）：")
print(f"  末态 x = {log[-1,1]:+.4f} m（目标 {target}）")
print(f"  末态 θ = {log[-1,2]:+.3f}°")
print(f"  最大 θ = {np.max(np.abs(log[:,2])):.2f}°")
for i in range(0, len(log), len(log)//10):
    print(f"  t={log[i,0]:5.2f}  x={log[i,1]:+7.4f}  θ={log[i,2]:+7.2f}°  u={log[i,3]:+6.2f}")

np.save(r"D:\stm32\webots_pendulum\design\lqi_gain.npy", K_aug)
print("\n增益已保存到 design/lqi_gain.npy")
