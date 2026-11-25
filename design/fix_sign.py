# 修正 A、B 的符号后重新求解 LQR
import numpy as np
import control as ct

M, m, L = 1.0, 0.2, 0.5
l = L / 2
I = m * L * L / 12
b = 0.05
g = 9.81

D = (M + m) * (I + m * l * l) - (m * l) ** 2

# 标准 cart-pole 线性化（θ 从竖直向上量起）
#   推导要点：
#     (M+m)ẍ + m l θ̈ = u  - b ẋ
#     (I+ml²)θ̈ + m l ẍ - m g l θ = 0
#   消去 θ̈ 得 ẍ，消去 ẍ 得 θ̈：
#     ẍ = [(I+ml²)(u - bẋ) - (ml)² g θ] / D ... 整理后 B_x = (I+ml²)/D
#     θ̈ = [m l (u - bẋ) + (M+m) m g l θ] ... 注意 u 的系数是负的
A = np.array([
    [0.0, 1.0, 0.0, 0.0],
    [0.0, -(I + m * l * l) * b / D, -(m * m * l * l * g) / D, 0.0],
    [0.0, 0.0, 0.0, 1.0],
    [0.0, m * l * b / D, (M + m) * m * g * l / D, 0.0],
])
# 关键修正：B 的第四行是 -ml/D，之前写成 +ml/D，导致 LQR 整定出正反馈
B = np.array([[0.0],
              [(I + m * l * l) / D],
              [0.0],
              [-m * l / D]])

print("修正后的 A、B：")
print("A[3,1] =", f"{A[3,1]:.4f}", "（原 +0.1429，现应为负）")
print("B[3]   =", f"{B[3,0]:.4f}", "（原 +2.8571，现应为负）")

Q = np.diag([10.0, 1.0, 200.0, 10.0])
R = np.array([[0.5]])
K, _, _ = ct.lqr(ct.ss(A, B, np.eye(4), np.zeros((4, 1))), Q, R)
K = np.asarray(K).reshape(-1)
print("\n新的 LQR 增益 K =", np.array2string(K, precision=4))

ev = np.linalg.eigvals(A - B @ K.reshape(1, -1))
print("闭环极点：", np.array2string(ev, precision=3))

# 线性仿真验证
dt = 0.002
x = np.array([0.0, 0.0, np.deg2rad(8.0), 0.0])
hist = []
for step in range(int(6.0 / dt)):
    u = float(np.clip(-K @ x, -12, 12))
    x = x + (A @ x + B.reshape(-1) * u) * dt
    hist.append((step * dt, x[0], np.rad2deg(x[2]), u))
    if abs(x[2]) > np.deg2rad(60):
        print(f"\n发散！t={step*dt:.2f}s")
        break
else:
    print(f"\n线性仿真通过：末态 x={x[0]:+.4f} m, θ={np.rad2deg(x[2]):+.3f}°, 末态 u={u:+.3f} N")

print("\n控制律: u = -(k1*x + k2*xdot + k3*theta + k4*thetadot)")
print("  k1 =", f"{K[0]:.4f}")
print("  k2 =", f"{K[1]:.4f}")
print("  k3 =", f"{K[2]:.4f}")
print("  k4 =", f"{K[3]:.4f}")
