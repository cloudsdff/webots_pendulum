"""被动测试：给摆杆一个冲量，看它能否自由摆动到底（验证没有碰撞卡住）"""
import os
from controller import Supervisor

robot = Supervisor()
dt = 0.002
pole = robot.getDevice("pole_sensor")
pole.enable(2)
left = robot.getDevice("left_motor")
right = robot.getDevice("right_motor")
left.setPosition(float("inf"))
right.setPosition(float("inf"))
left.setTorque(0.0)
right.setTorque(0.0)

node = robot.getFromDef("POLE")

res = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "results"))
os.makedirs(res, exist_ok=True)
f = open(os.path.join(res, "passive.csv"), "w", encoding="utf-8")
f.write("t,theta\n")

t = 0.0
nextp = 0.0
kicked = False
max_abs = 0.0
while robot.step(2) != -1:
    t = robot.getTime()
    if t >= 0.20 and not kicked:
        node.addForce([0.05 / dt, 0, 0], True)
        kicked = True
    th = pole.getValue()
    max_abs = max(max_abs, abs(th))
    f.write(f"{t:.4f},{th:.6f}\n")
    if t >= nextp:
        nextp += 0.5
        print(f"t={t:5.2f}  theta={th*57.2958:+8.2f} deg")
    if t > 4.0:
        break
f.close()
print(f"max |theta| = {max_abs*57.2958:.2f} deg")