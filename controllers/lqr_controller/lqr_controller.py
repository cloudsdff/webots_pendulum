#!/usr/bin/env python3
"""
任务03-A 一阶倒立摆 —— LQI 控制器（LQR + 积分增广）

控制律
------
    状态 x = [x - x_ref, ẋ, θ, θ̇, ξ]，ξ = ∫(x - x_ref) dt
    u = -(k_x·e + k_v·ẋ + k_θ·θ + k_ω·θ̇ + k_i·ξ)

为什么加积分项
--------------
纯状态反馈时，轮子滚动阻力这类"模型里没有的阻尼"会造成稳态位置误差
（实测目标 0.5 m 只走到 0.049 m）。加上 ξ 后稳态误差被消掉。

执行方式
--------
Webots 里不用轮子力矩：RotationalMotor 在 setPosition(INFINITY) 下不会进入
力矩控制模式，setTorque() 几乎不产生牵引力（实测 τ=0.3 N·m 作用 1 秒只走 0.0146 m）。
改为 Supervisor 的 addForce() 直接把 u 施加在车体质心上，和模型里的 u 完全对应。

场景（controllerArgs 第 1 个参数）
----------------------------------
    step     2.0 s 时目标位置从 0 跳到 TARGET
    impulse  3.0 s 时给摆杆一个冲量
    initial  初始就给一个偏角，看恢复过程
"""

import math
import os
import sys

import numpy as np
from controller import Supervisor

# ---------------- 参数 ----------------
DT = 0.002              # 控制周期 2 ms（500 Hz）
U_MAX = 12.0            # 力限幅 (N)
THETA_LIMIT = math.radians(70.0)
RUN_TIME = 12.0
STEP_TIME = 2.0
IMPULSE_TIME = 3.0
IMPULSE_FORCE = 10.0    # 冲量换算成一步的力（N，作用一个基础时间步 1 ms）
# 扰动脉冲：用 20 ms 的恒力实现，等效冲量 = PULSE_FORCE * PULSE_DURATION
# （单步冲量在 Webots 里等效成极大瞬时力，数值不稳定且量级难控）
PULSE_FORCE = 10.0      # N
PULSE_DURATION = 0.02   # s  -> 0.2 N·s

KICK_FORCE = 8.0        # 初始扰动（N，作用一个基础时间步）
PRINT_EVERY = 0.5
# 参考轨迹一阶滤波时间常数：目标突变时，让参考值平滑过渡。
# 倒立摆是非最小相位系统（车要先往反方向动才能把杆带过去），
# 目标阶跃直接给进去必然大超调；加滤波后超调从 52% 降到 18%（线性仿真验证）
REF_TAU = 1.2

# LQI 增益（design/design_lqi.py 求解，Q=diag(10,1,200,10,80), R=0.5）
K = np.array([-10.1528, -8.5170, -51.2603, -9.4372, -5.4772])

SCENARIO = sys.argv[1] if len(sys.argv) > 1 and sys.argv[1] in ("step", "impulse", "initial") else "step"
TARGET = float(sys.argv[2]) if len(sys.argv) > 2 else 0.5


class LqiController:
    def __init__(self, robot):
        self.robot = robot
        self.dt = DT

        self.pole_sensor = robot.getDevice("pole_sensor")
        self.pole_sensor.enable(int(DT * 1000))

        # 车体就是 Supervisor 自己：getSelf() 一定拿得到，
        # 而 getFromDef("CART") 在本工程里会返回 None（DEF 名没被识别），踩过
        self.cart = robot.getSelf()
        self.pole = robot.getFromDef("POLE")
        if self.pole is None:
            print("ERROR: DEF POLE 没找到")

        self.x = 0.0
        self.prev_x = None
        self.xdot = 0.0
        self.theta = 0.0
        self.prev_theta = None
        self.thetadot = 0.0
        self.xi = 0.0
        self.target = 0.0
        self.ref = 0.0

        self.t = 0.0
        self.next_print = 0.0
        self.kicked = False
        self.pulse_until = 0.0
        self.impulsed = False

        res = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                           "..", "..", "results"))
        os.makedirs(res, exist_ok=True)
        self.path = os.path.join(res, f"lqi_{SCENARIO}.csv")
        self.csv = open(self.path, "w", encoding="utf-8")
        self.csv.write("t,x,xdot,theta,thetadot,u,xi\n")
        print(f"[LQI] 场景={SCENARIO} 目标={TARGET} 输出={self.path}")

    def read_state(self):
        theta = self.pole_sensor.getValue()
        if self.prev_theta is not None:
            d = theta - self.prev_theta
            while d > math.pi:
                d -= 2 * math.pi
            while d < -math.pi:
                d += 2 * math.pi
            self.thetadot = d / self.dt
        self.prev_theta = theta
        self.theta = theta

        if self.cart is not None:
            x_now = self.cart.getPosition()[0]
            if self.prev_x is not None:
                self.xdot = (x_now - self.prev_x) / self.dt
            self.prev_x = x_now
            self.x = x_now

    def compute(self):
        # 参考滤波
        self.ref += (self.target - self.ref) * self.dt / REF_TAU
        e = self.x - self.ref
        self.xi += e * self.dt
        self.xi = max(min(self.xi, 3.0), -3.0)

        state = np.array([e, self.xdot, self.theta, self.thetadot, self.xi])
        u = float(-K @ state)
        return float(np.clip(u, -U_MAX, U_MAX))

    def apply(self, u):
        if self.cart is not None:
            self.cart.addForce([u, 0.0, 0.0], False)

    def run(self):
        while self.robot.step(int(self.dt * 1000)) != -1:
            self.t = self.robot.getTime()

            # 每个场景都先给一个很小的扰动，避免"完全竖直"这种理想平衡
            if self.t >= 0.20 and not self.kicked:
                # 扰动作用在车体上：车被横向推一下，摆杆靠惯性自然倾斜
                if self.cart is not None:
                    self.cart.addForce([KICK_FORCE, 0.0, 0.0], False)
                self.kicked = True

            if SCENARIO == "initial" and self.t >= 0.5 and not self.impulsed:
                self.pulse_until = self.t + PULSE_DURATION
                self.impulsed = True

            if SCENARIO == "step" and self.t >= STEP_TIME and self.target == 0.0:
                self.target = TARGET
                print(f"[{self.t:5.2f}] 阶跃：目标 -> {self.target:+.2f} m")

            if SCENARIO == "impulse" and self.t >= IMPULSE_TIME and not self.impulsed:
                self.pulse_until = self.t + PULSE_DURATION
                self.impulsed = True
                print(f"[{self.t:5.2f}] 脉冲扰动 {IMPULSE_FORCE} N·1ms")

            self.read_state()
            u = self.compute()
            self.apply(u)

            # 施加扰动脉冲（作用 20 ms）
            if self.t < self.pulse_until and self.cart is not None:
                self.cart.addForce([PULSE_FORCE, 0.0, 0.0], False)

            self.csv.write(
                f"{self.t:.4f},{self.x:.6f},{self.xdot:.6f},"
                f"{self.theta:.6f},{self.thetadot:.6f},{u:.4f},{self.xi:.6f}\n"
            )

            if self.t >= self.next_print:
                self.next_print += PRINT_EVERY
                print(f"t={self.t:5.2f}  x={self.x:+7.4f}  θ={math.degrees(self.theta):+7.2f}°  "
                      f"u={u:+6.2f}  ξ={self.xi:+6.3f}")

            if abs(self.theta) > THETA_LIMIT:
                print(f"[{self.t:5.2f}] 摆杆倒下（{math.degrees(self.theta):.1f}°）")
                break
            if self.t >= RUN_TIME:
                print("[结束] 达到设定时长")
                break

        self.csv.close()
        self.apply(0.0)


def main():
    robot = Supervisor()
    LqiController(robot).run()


if __name__ == "__main__":
    main()
