"""诊断：对比传感器角度与摆杆节点的真实朝向"""
import math
import os
from controller import Supervisor

robot = Supervisor()
pole_sensor = robot.getDevice("pole_sensor")
pole_sensor.enable(2)
pole = robot.getFromDef("POLE")

res = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "results"))
os.makedirs(res, exist_ok=True)
f = open(os.path.join(res, "diag.csv"), "w", encoding="utf-8")
f.write("t,sensor_deg,real_deg,z\n")

t = 0.0
nextp = 0.0
kicked = False
while robot.step(2) != -1:
    t = robot.getTime()
    if t >= 0.2 and not kicked:
        pole.addForce([10.0, 0, 0], True)     # 10 N 一个仿真步
        kicked = True

    # 传感器角度
    sensor = pole_sensor.getValue()

    # 节点真实朝向：取局部 z 轴在世界坐标下的方向
    R = pole.getOrientation()          # 3x3 行主序
    zx, zy, zz = R[2], R[5], R[8]      # 第三列 = 局部 z 轴
    real = math.atan2(zx, zz)          # 相对竖直方向的倾角
    pos = pole.getPosition()

    f.write(f"{t:.4f},{math.degrees(sensor):.4f},{math.degrees(real):.4f},{pos[2]:.5f}\n")
    if t >= nextp:
        nextp += 0.5
        print(f"t={t:5.2f}  sensor={math.degrees(sensor):+8.2f}°  real={math.degrees(real):+8.2f}°  z={pos[2]:.4f}")
    if t > 3.0:
        break
f.close()