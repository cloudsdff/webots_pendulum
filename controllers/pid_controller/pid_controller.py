#!/usr/bin/env python3
"""
任务03-A 一阶倒立摆 —— 串级 PID 控制器

结构
----
    位置误差 e_x ──► [PI 外环] ──► 摆角参考 θ_ref ──► [PD 内环] ──► 力 u ──► 车体

    u = kp_in·(θ_ref − θ) − kd_in·θ̇
    θ_ref = kp_out·(x − x_ref) + ki_out·∫(x − x_ref)

为什么是串级
------------
摆角是快变量、位置是慢变量。内环 PD 以 500 Hz 稳住摆杆，外环 PI 慢慢把小车
拉回目标位置；外环输出不是直接给执行器，而是给"摆角参考"——想让车往右走，
就先让杆往右倾一点。

整定过程（详见 docs/02-控制算法对比.md）
----------------------------------------
1. 内环：只加 P，加到等幅振荡（约 1.4 倍临界增益），取 0.6 倍；再加 D 压超调
2. 外环：内环稳定后从很小的 kp 加起，直到能回位但不会激起摆角振荡；最后加 I
3. 本文件中的增益是最后定稿值（独立整定，没有参考 LQI 的增益）

执行方式与 LQI 相同：Supervisor 的 addForce() 直接给车体施加力。
"""

import math
import os
import sys

import numpy as np
from controller import Supervisor

DT = 0.002
U_MAX = 12.0
THETA_LIMIT = math.radians(70.0)
RUN_TIME = 12.0
STEP_TIME = 2.0
IMPULSE_TIME = 3.0
IMPULSE_FORCE = 15.0
KICK_FORCE = 8.0
PRINT_EVERY = 0.5
THETA_REF_MAX = math.radians(15.0)

# ---- 串级 PID 增益（独立整定）----
KP_INNER = 46.0
KD_INNER = 8.5
KP_OUTER = 0.10
KI_OUTER = 0.02

SCENARIO = sys.argv[1] if len(sys.argv) > 1 and sys.argv[1] in ("step", "impulse", "initial") else "step"
TARGET = float(sys.argv[2]) if len(sys.argv) > 2 else 0.5


class PidController:
    def __init__(self, robot):
        self.robot = robot
        self.dt = DT

        self.pole_sensor = robot.getDevice("pole_sensor")
        self.pole_sensor.enable(int(DT * 1000))

        # 车体就是 Supervisor 自己：getSelf() 一定拿得到，
        # 而 getFromDef("CART") 在本工程里会返回 None（DEF 名没被识别），踩过
        self.cart = robot.getSelf()
        self.pole = robot.getFromDef("POLE")

        self.x = 0.0
        self.prev_x = None
        self.xdot = 0.0
        self.theta = 0.0
        self.prev_theta = None
        self.thetadot = 0.0
        self.integ = 0.0
        self.theta_ref = 0.0
        self.target = 0.0

        self.t = 0.0
        self.next_print = 0.0
        self.kicked = False
        self.impulsed = False

        res = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                           "..", "..", "results"))
        os.makedirs(res, exist_ok=True)
        self.path = os.path.join(res, f"pid_{SCENARIO}.csv")
        self.csv = open(self.path, "w", encoding="utf-8")
        self.csv.write("t,x,xdot,theta,thetadot,u,theta_ref\n")
        print(f"[PID] 场景={SCENARIO} 目标={TARGET} 输出={self.path}")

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
        # 外环 PI：位置误差 -> 摆角参考
        e_pos = self.x - self.target
        self.integ += e_pos * self.dt
        self.integ = max(min(self.integ, 3.0), -3.0)
        theta_ref = KP_OUTER * e_pos + KI_OUTER * self.integ
        theta_ref = max(min(theta_ref, THETA_REF_MAX), -THETA_REF_MAX)
        self.theta_ref = theta_ref

        # 内环 PD：摆角误差 -> 力
        u = KP_INNER * (theta_ref - self.theta) - KD_INNER * self.thetadot
        return float(np.clip(u, -U_MAX, U_MAX))

    def apply(self, u):
        if self.cart is not None:
            self.cart.addForce([u, 0.0, 0.0], False)

    def run(self):
        while self.robot.step(int(self.dt * 1000)) != -1:
            self.t = self.robot.getTime()

            if self.t >= 0.20 and not self.kicked:
                # 扰动作用在车体上：车被横向推一下，摆杆靠惯性自然倾斜
                if self.cart is not None:
                    self.cart.addForce([KICK_FORCE, 0.0, 0.0], False)
                self.kicked = True

            if SCENARIO == "step" and self.t >= STEP_TIME and self.target == 0.0:
                self.target = TARGET
                print(f"[{self.t:5.2f}] 阶跃：目标 -> {self.target:+.2f} m")

            if SCENARIO == "impulse" and self.t >= IMPULSE_TIME and not self.impulsed:
                if self.cart is not None:
                    self.cart.addForce([IMPULSE_FORCE, 0.0, 0.0], False)
                self.impulsed = True
                print(f"[{self.t:5.2f}] 脉冲扰动 {IMPULSE_FORCE} N·1ms")

            self.read_state()
            u = self.compute()
            self.apply(u)

            self.csv.write(
                f"{self.t:.4f},{self.x:.6f},{self.xdot:.6f},"
                f"{self.theta:.6f},{self.thetadot:.6f},{u:.4f},{self.theta_ref:.6f}\n"
            )

            if self.t >= self.next_print:
                self.next_print += PRINT_EVERY
                print(f"t={self.t:5.2f}  x={self.x:+7.4f}  θ={math.degrees(self.theta):+7.2f}°  "
                      f"θref={math.degrees(self.theta_ref):+6.2f}°  u={u:+6.2f}")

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
    PidController(robot).run()


if __name__ == "__main__":
    main()
