"""正确生成参数摄动 world：只在 DEF POLE 之后的摆杆区块内替换，不碰车体"""
import os
import subprocess

ROOT = r"D:\stm32\webots_pendulum"
SRC = os.path.join(ROOT, "worlds", "cart_pole.wbt")

CASES = [
    ("mass_low",  "0.14", "0.5", "摆杆质量 -30%"),
    ("mass_high", "0.26", "0.5", "摆杆质量 +30%"),
    ("len_short", "0.2",  "0.40", "摆杆长度 -20%"),
    ("len_long",  "0.2",  "0.60", "摆杆长度 +20%"),
]

text = open(SRC, encoding="utf-8").read()
marker = "endPoint DEF POLE Solid"
idx = text.index(marker)
head, tail = text[:idx], text[idx:]

for name, mass, length, desc in CASES:
    t = tail

    # 1) 杆质量：摆杆区块内第一处 "mass 0.2"
    t = t.replace("mass 0.2", f"mass {mass}", 1)

    # 2) 杆长：视觉 Box / 碰撞 Box / 两个 Transform 的 z 偏移
    L = float(length)
    t = t.replace("Box { size 0.018 0.018 0.5 }", f"Box {size_line(L)}", 1) if False else t
    t = t.replace("Box { size 0.018 0.018 0.5 }",
                  "Box { size 0.018 0.018 %.2f }" % L, 1)
    t = t.replace("translation 0 0 0.25", "translation 0 0 %.2f" % (L / 2), 1)
    t = t.replace("translation 0 0 0.5", "translation 0 0 %.2f" % L, 1)
    t = t.replace("translation 0 0 0.28", "translation 0 0 %.2f" % (L / 2 + 0.03), 1)
    t = t.replace("Box { size 0.018 0.018 0.44 }",
                  "Box { size 0.018 0.018 %.2f }" % (L - 0.06), 1)

    # 3) 控制器与场景
    t = t.replace('controller "pid_controller"', 'controller "lqr_controller"')
    t = t.replace('controller "lqr_controller"', 'controller "lqr_controller"')
    import re
    t = re.sub(r'controllerArgs \[[^\]]*\]', 'controllerArgs [ "step", "0.5" ]', t, count=1)

    out = os.path.join(ROOT, "worlds", f"perturb_{name}.wbt")
    open(out, "w", encoding="utf-8", newline="\n").write(head + t)
    print(f"生成 {name}: 质量={mass} 长度={length} ({desc})")

# 校验：车体质量必须仍是 1.0
for name, _, _, _ in CASES:
    p = os.path.join(ROOT, "worlds", f"perturb_{name}.wbt")
    txt = open(p, encoding="utf-8").read()
    cart_mass_ok = "mass 1.0" in txt
    pole_seg = txt[txt.index(marker):]
    m = pole_seg.split("mass ")[1].split()[0] if "mass " in pole_seg else "?"
    print(f"  校验 {name}: 车体质量 1.0 存在={cart_mass_ok}  摆杆质量={m}")
