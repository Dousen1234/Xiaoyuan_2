#!/usr/bin/env python3
"""生成简化 MJCF 模型（models/walker_simple.xml）—— MuJoCo 后端被控对象。

运动学口径（与 src/core/kinematics.cpp 的 legForward 严格一致，m）：
  tip = [ s·sin(q1), −s·cos(q1), L1 + c ]
  s = L2·sin(q2) + La·sin(q2+q3+eps)，c = L2·cos(q2) + La·cos(q2+q3+eps)
  L1=0.125, L2=0.256, L4=0.232, D1=0.070, La=√(L4²+D1²), eps=atan2(D1,L4)

等价关节链推导（勿按"腿下垂"直觉改轴向）：
  q=0 时 tip=(0,−D1, L1+L2+L4)，链在模型里朝 +z。
  root(0,0,L1) → Y1 轴(0,0,1)（零位与 tip 共线，规范自由度）
  → P1 轴(1,0,0)，大臂沿 +z 长 L2（Rx(q) 把 +z 转向 −y：与 FK s·(sin q1,−cos q1) 一致）
  → P2 轴(1,0,0)（同点，无平移——侧偏 70mm 已折进 eps/La）
  → Y2 轴 = 小臂方向 d4=(0,−D1,L4)/La（零位 tip 在轴上，规范自由度）
  → tip site 在 La·d4 = (0,−D1,L4)。
  验证：∂tip/∂q1 = z×tip = (D1,0,0) = FK J 第一列 ✓；
        ∂tip/∂q2 = x×(0,−D1,L4) = (0,−L4,−D1) = FK J 第二列 ✓；
        ∂tip/∂q3 同 ✓；∂tip/∂q4 = d4×(La·d4) = 0 = FK（q4 不映射足端）✓。

被控对象两种模式：
  calibrated（默认，对照简化 Sim）：gravity=0；每关节 armature=0.15 等效惯量、
    damping=ff_b、frictionloss=ff_Fc·min(1,0.01/db)；经验重力 A·cosq+B·sinq+C
    （ff×1.05）由后端 qfrc_applied 逐拍施加（与 SimBackend 完全同口径）。
    连杆质量取小值（0.05/0.2/0.05/0.15 kg），多体残余惯量 ≲0.03 kg·m²。
  full（真多体，供 URDF 阶段）：gravity=−9.81，质量 0.5/2/0.5/1.5 kg，
    armature=0.01，无经验重力注入。

浮动基座（方案 B，用户确认）：base 带 x 向 slide 关节（导轨方向），
机身沿导轨平移；手爪锚点钉死不动，支撑足夹持反推机身。
初始 base_x 由后端按"两腿名义足端中点居中"设置。

手爪：每腿 1 个 mocap 锚 + connect（仅位置 3 约束，姿态不锁）。
connect 的 anchor 属性是 body1（mocap）局部系的连接点；body2 侧连接点由
编译器在 qpos0 处对齐求出 —— 因此 mocap 初始 pos 必须放在 qpos0 的末端
世界位置，anchor="0 0 0" 即把末端（site 同一局部点）钉到 mocap 原点。
后端在 Closed 确认时把 mocap_pos 移到当前末端世界位置再激活 —— 夹在哪就
锚在哪，之后不再移动（真实夹持物理）。齿隙不在 MJCF 内建（后端混合模型处理）。

用法：python3 tools/gen_mjcf.py [--mode calibrated|full] [--out PATH]
"""
import argparse
import json
import math
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def load_joint_params():
    txt = (ROOT / "params/legs_joint_params.json").read_text()
    txt = re.sub(r"//[^\n]*", "", txt)
    d = json.loads(txt)
    return {leg["name"]: leg["joints"] for leg in d["legs"]
            if leg["name"] in ("A", "B")}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", choices=["calibrated", "full"], default="calibrated")
    ap.add_argument("--out", default=str(ROOT / "models/walker_simple.xml"))
    ap.add_argument("--z-rail", type=float, default=0.520,
                    help="轨道高度 m（默认 0.520；须与 ws_walk --z-rail 一致）")
    args = ap.parse_args()
    cal = args.mode == "calibrated"

    joints = load_joint_params()
    L1, L2, D1, L4 = 0.125, 0.256, 0.070, 0.232
    La = math.hypot(L4, D1)
    eps = math.atan2(D1, L4)
    d4 = (0.0, -D1 / La, L4 / La)   # 小臂方向（elbow/fore 系）
    Smax = 0.210                    # 导轨覆盖 V3
    y_rail, z_rail = -0.160, args.z_rail

    masses = [0.05, 0.20, 0.05, 0.15] if cal else [0.5, 2.0, 0.5, 1.5]
    armature = 0.15 if cal else 0.01

    meta_eq = []
    for leg in ("A", "B"):
        for j in joints[leg]:
            db = j.get("ff_velocity_deadband", 0.005)
            meta_eq.append(dict(
                leg=leg,
                b=j["ff_b"], Fc=j["ff_Fc"] * min(1.0, 0.01 / db),
                A=j["ff_A"] * 1.05, B=j["ff_B"] * 1.05, C=j["ff_C"] * 1.05,
                qmin=math.radians(j["joint_position_min_deg"]),
                qmax=math.radians(j["joint_position_max_deg"])))

    out = []
    w = out.append
    w('<mujoco model="walker_simple">')
    w('  <!-- 由 tools/gen_mjcf.py 生成，勿手改；mode=%s -->' % args.mode)
    w('  <compiler angle="radian" autolimits="true"/>')
    gz = "0 0 0" if cal else "0 0 -9.81"
    w('  <option timestep="0.001" gravity="%s" integrator="implicitfast"/>' % gz)
    w('  <visual><global offwidth="1280" offheight="720"/>'
      '<headlight diffuse="0.6 0.6 0.6" ambient="0.3 0.3 0.3"/></visual>')
    w('  <default>')
    w('    <joint armature="%.3f" limited="true"/>' % armature)
    w('    <geom contype="0" conaffinity="0" density="0"/>')
    # 刚性夹持：时间常数≈2×timestep（0.004 在质量缩放后仍软，实测 2° 蠕变）
    w('    <equality solref="0.002 1" solimp="0.99 0.999 0.0001"/>')
    w('  </default>')
    w('  <asset>')
    w('    <material name="legA" rgba="0.25 0.55 0.9 1"/>')
    w('    <material name="legB" rgba="0.9 0.55 0.25 1"/>')
    w('    <material name="rail" rgba="0.55 0.55 0.55 1"/>')
    w('    <material name="anchor" rgba="0.2 0.8 0.3 1"/>')
    w('  </asset>')
    w('  <worldbody>')
    w('    <light pos="0 -1.5 2" dir="0 0.5 -1"/>')
    w('    <geom name="floor" type="plane" size="2 2 0.05" pos="0 0 -0.05"'
      ' rgba="0.85 0.85 0.85 1"/>')
    base_range = Smax + 2.00   # 覆盖 ≥12 个 V1 周期（每周期 2S=0.32m）+ hold 滞后余量
    w('    <geom name="rail" type="capsule" fromto="%.3f %.3f %.3f %.3f %.3f %.3f"'
      ' size="0.008" material="rail"/>' % (-base_range, y_rail, z_rail,
                                           base_range, y_rail, z_rail))
    w('    <body name="base" pos="0 0 0">')
    # 浮动基座：x 向滑轨（方案 B）。armature=机身等效质量（calibrated 取
    # 4kg 量级，full/URDF 阶段用真实质量）；无摩擦（导轨滑车理想化）。
    # 行程覆盖多次行走：start 把初始 base_x 居中到 0，±(Smax+S) 给 N 个
    # 周期留余量（每周期机身前进 2S）。
    base_m = 4.0 if cal else 12.0
    w('      <joint name="base_x" type="slide" axis="1 0 0"'
      ' range="%.3f %.3f" armature="%.3f" damping="0" frictionloss="0"/>'
      % (-base_range, base_range, base_m))
    w('      <geom name="base_box" type="box" size="0.09 0.09 0.03" pos="0 0 0.03"'
      ' rgba="0.3 0.3 0.35 1" mass="%.3f"/>' % base_m)

    jnames = ("Y1", "P1", "P2", "Y2")
    for li, leg in enumerate(("A", "B")):
        mat = "legA" if li == 0 else "legB"
        e = meta_eq[li * 4:(li + 1) * 4]
        w('      <body name="%s_root" pos="0 0 %.3f">' % (leg, L1))
        w('        <joint name="%s_Y1" type="hinge" axis="0 0 1" range="%.4f %.4f"'
          ' damping="%.4f" frictionloss="%.4f"/>'
          % (leg, e[0]["qmin"], e[0]["qmax"], e[0]["b"], e[0]["Fc"]))
        w('        <geom name="%s_l0" type="capsule" fromto="0 0 -0.02 0 0 0.02"'
          ' size="0.03" material="%s" mass="%.3f"/>' % (leg, mat, masses[0]))
        w('        <body name="%s_upper" pos="0 0 0">' % leg)
        w('          <joint name="%s_P1" type="hinge" axis="1 0 0" range="%.4f %.4f"'
          ' damping="%.4f" frictionloss="%.4f"/>'
          % (leg, e[1]["qmin"], e[1]["qmax"], e[1]["b"], e[1]["Fc"]))
        w('          <geom name="%s_l1" type="capsule" fromto="0 0 0 0 0 %.3f"'
          ' size="0.025" material="%s" mass="%.3f"/>' % (leg, L2, mat, masses[1]))
        w('          <body name="%s_elbow" pos="0 0 %.3f">' % (leg, L2))
        w('            <joint name="%s_P2" type="hinge" axis="1 0 0" range="%.4f %.4f"'
          ' damping="%.4f" frictionloss="%.4f"/>'
          % (leg, e[2]["qmin"], e[2]["qmax"], e[2]["b"], e[2]["Fc"]))
        w('            <geom name="%s_l2" type="sphere" size="0.022"'
          ' material="%s" mass="%.3f"/>' % (leg, mat, masses[2]))
        w('            <body name="%s_fore" pos="0 0 0">' % leg)
        w('              <joint name="%s_Y2" type="hinge" axis="%.6f %.6f %.6f"'
          ' range="%.4f %.4f" damping="%.4f" frictionloss="%.4f"/>'
          % (leg, d4[0], d4[1], d4[2],
             e[3]["qmin"], e[3]["qmax"], e[3]["b"], e[3]["Fc"]))
        w('              <geom name="%s_l3" type="capsule"'
          ' fromto="0 0 0 %.5f %.5f %.5f" size="0.02" material="%s" mass="%.3f"/>'
          % (leg, d4[0] * La, d4[1] * La, d4[2] * La, mat, masses[3]))
        w('              <site name="%s_tip" pos="%.5f %.5f %.5f" size="0.012"'
          ' rgba="1 0.2 0.2 1"/>' % (leg, d4[0] * La, d4[1] * La, d4[2] * La))
        w('            </body>')
        w('          </body>')
        w('        </body>')
        w('      </body>')
    w('    </body>')

    # 手爪锚点 mocap（每腿 1 个；后端在夹持确认时移到末端实际位置）。
    # 初始 pos = qpos0 末端世界位置 (0,−D1,L1+L2+L4)，connect 编译对齐用
    tip0 = (0.0, -D1, L1 + L2 + L4)
    for leg in ("A", "B"):
        w('    <body name="%s_grip" mocap="true" pos="%.5f %.5f %.5f">'
          % (leg, tip0[0], tip0[1], tip0[2]))
        w('      <geom type="sphere" size="0.014" material="anchor"/>')
        w('    </body>')
    w('  </worldbody>')

    w('  <actuator>')
    for leg in ("A", "B"):
        for jn in jnames:
            w('    <motor name="m_%s_%s" joint="%s_%s" gear="1" ctrlrange="-30 30"'
              ' forcerange="-30 30"/>' % (leg, jn, leg, jn))
    w('  </actuator>')

    w('  <equality>')
    for leg in ("A", "B"):
        # connect：仅位置约束，姿态不锁（Y2 仍可转）。anchor 为 mocap 局部原点
        w('    <connect name="w_%s_grip" body1="%s_grip" body2="%s_fore"'
          ' anchor="0 0 0" active="false"/>' % (leg, leg, leg))
    w('  </equality>')
    w('</mujoco>')

    Path(args.out).write_text("\n".join(out) + "\n")
    print("written:", args.out)

    meta = dict(mode=args.mode, L1=L1, L2=L2, D1=D1, L4=L4, La=La, eps=eps,
                y_rail=y_rail, z_rail=z_rail, eq=meta_eq)
    mp = Path(args.out).with_suffix(".meta.json")
    mp.write_text(json.dumps(meta, indent=1, ensure_ascii=False))
    print("written:", mp)


if __name__ == "__main__":
    main()