"""验证：Supervisor 直接给车体施加力，看是否符合 F = ma"""
import os
from controller import Supervisor

robot = Supervisor()
pole = robot.getDevice("pole_sensor")
pole.enable(2)
cart = robot.getFromDef("CART")

res = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "results"))
os.makedirs(res, exist_ok=True)
f = open(os.path.join(res, "forcetest.csv"), "w", encoding="utf-8")
f.write("t,x,vx,F\n")

F = 12.0     # N，作用 1 秒
t = 0.0
nextp = 0.0
x0 = cart.getPosition()[0]
prev_x = x0
while robot.step(2) != -1:
    t = robot.getTime()
    if t < 1.0:
        cart.addForce([F, 0, 0], False)
    p = cart.getPosition()[0]
    v = (p - prev_x) / 0.002
    prev_x = p
    f.write(f"{t:.4f},{p:.6f},{v:.6f},{F if t < 1.0 else 0.0:.3f}\n")
    if t >= nextp:
        nextp += 0.25
        print(f"t={t:5.2f}  x={p-x0:+9.4f} m  v={v:+8.3f} m/s")
    if t > 1.6:
        break
f.close()