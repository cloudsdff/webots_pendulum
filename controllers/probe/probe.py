"""探针：检查节点获取方式 + 力是否真的推动车体"""
import os
from controller import Supervisor

robot = Supervisor()
self_node = robot.getSelf()
def_cart = robot.getFromDef("CART")
def_pole = robot.getFromDef("POLE")

res = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "results"))
os.makedirs(res, exist_ok=True)
f = open(os.path.join(res, "probe.csv"), "w", encoding="utf-8")
f.write("t,x_self,x_def,F\n")

print("self:", self_node)
print("def CART:", def_cart)
print("def POLE:", def_pole)

x0s = self_node.getPosition()[0]
x0d = def_cart.getPosition()[0] if def_cart else 0.0

t = 0.0
while robot.step(2) != -1:
    t = robot.getTime()
    F = 0.0
    if 0.1 < t < 0.6:
        F = 10.0
        self_node.addForce([F, 0, 0], False)     # 作用在 Supervisor 自身（=cart）
    xs = self_node.getPosition()[0] - x0s
    xd = (def_cart.getPosition()[0] - x0d) if def_cart else 0.0
    f.write(f"{t:.4f},{xs:.6f},{xd:.6f},{F:.1f}\n")
    if t > 1.2:
        break
f.close()
print("done")