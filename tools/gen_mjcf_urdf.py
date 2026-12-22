#!/usr/bin/env python3
"""生成 URDF 真几何 MJCF（models/walker_urdf.xml）—— --dyn-model urdf 被控对象。

与 gen_mjcf.py（简化 calibrated 对象）的区别：
  · 几何/质量/质心/惯量全部取自用户 URDF（行进系统-投产版；质心/惯量待辨识，
    当前值为 SolidWorks 导出值）。重力 (0,0,−9.81) 真多体，后端不再注入
    经验重力（cfg.dyn_urdf 分支）。
  · 世界系 = URDF 系（+z 向上，腿链沿 −z 悬垂）。机体前进方向 = 世界 −y
    （控制系 +x_ctrl=−y_urdf）。
  · base_x slide 关节沿世界 +x（axis="1 0 0"，即前进方向；命名契约不变，
    baseX() 读数 = 沿前进方向位移，为正即前进）。J_M 用同型 hinge 保留（nq=9），
    锁 range=[0,0]（用户要求底盘全程 0 位；无执行器，锁定即恒 0）。
  · 关节轴取"qpos≡控制约定"口径（Y1: A=(0,0,−1)/B=(0,0,1)；P1/P2 统一 (0,−1,0)
    （世界 +x≡控制 s，两腿同式，同 calibrated 契约；URDF 原轴 ±y 的
    A/B 镜像由同步生成的 .ctrl.urdf 吸收——Pinocchio 装载该控制约定
    URDF，rigid ABI P 直传才正确）；Y2: A=(0,0,1)/B=(0,0,−1)），与
    rigid_model_abi 的 sy1/sy2 完全一致 → ctrl=sign·R·τ 与反馈
    motor_q=qpos·R·sign 经 MitCtl 双重 sign 抵消后自洽，后端零符号改动。
    软限位用软件值（比 URDF 机械限位紧，用户确认）。
  · 共线修正（用户确认）：H 相对 Y2 偏置 (+D1_x,0,−0.129)（与 Y2 侧偏
    同向叠加），小臂总长 L4=232.91mm；URDF 字面矢量合成 165.6mm 与
    真实机械不符（z=580 不可达）。
  · 摩擦：damping=ff_b、frictionloss=ff_Fc·min(1,0.01/db)（与 calibrated
    同口径）；armature=0（URDF 惯量为真值；电机侧惯量由后端齿隙混合模型
    动态并入）。P 关节齿隙仍由后端混合模型处理。
  · 初始位形：两腿全零位（竖直），两爪世界间距 450mm（髋 ±225mm 决定，
    base_x0=0）。tip site = H link 原点（J_A_H xyz），与 urdfGeometry()
    平面 FK 等价（Y2 绕 tip 轴旋转，tip 在轴上）。
  · 手爪 connect/mocap 契约与 gen_mjcf.py 相同（w_{leg}_grip、{leg}_grip、
    {leg}_tip）；grip_hold 模式下由 setSupport 边沿切锚。

同时输出控制约定 URDF（<out 去扩展名>.ctrl.urdf，Pinocchio 装载用）与
.meta.json（ctrl_urdf 字段指向它）。ws_walk --dyn-model urdf 从
--mj-model 同名推导 .ctrl.urdf 路径。

用法：python3 tools/gen_mjcf_urdf.py [--urdf PATH] [--out PATH]
"""
import argparse
import json
import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
URDF_DEFAULT = ROOT / "URDF/行进系统-投产版-urdf/urdf/行进系统-投产版-urdf.urdf"


def load_joint_params():
    txt = (ROOT / "params/legs_joint_params.json").read_text()
    txt = re.sub(r"//[^\n]*", "", txt)
    d = json.loads(txt)
    return {leg["name"]: leg["joints"] for leg in d["legs"]
            if leg["name"] in ("A", "B")}


def vec(s):
    return [float(x) for x in s.split()]


def fmt(v):
    return " ".join("%.9g" % x for x in v)


def rpy_matrix(r, p, y):
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def mat_vec(M, v):
    return [sum(M[i][j] * v[j] for j in range(3)) for i in range(3)]


def mat_mul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)]
            for i in range(3)]


def mat_t(A):
    return [[A[j][i] for j in range(3)] for i in range(3)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--urdf", default=str(URDF_DEFAULT))
    ap.add_argument("--out", default=str(ROOT / "models/walker_urdf.xml"))
    args = ap.parse_args()

    tree = ET.parse(args.urdf).getroot()
    links = {l.get("name"): l for l in tree.findall("link")}
    joints = {j.get("name"): j for j in tree.findall("joint")}
    params = load_joint_params()

    # 每腿关节链（parent→child 顺序）+ 软限位/摩擦（软件口径）
    chain = {}
    meta_eq = []
    for leg in ("A", "B"):
        chain[leg] = []
        for k, jn in enumerate(("Y1", "P1", "P2", "Y2")):
            j = joints["J_%s_%s" % (leg, jn)]
            pj = params[leg][k]
            db = pj.get("ff_velocity_deadband", 0.005)
            # 直驱 Y 关节：转子惯量/阻尼恒耦合 → 常值 armature=Jm、
            # damping=1.2·ff_b（与后端齿隙模型 Jm=0.25J、bm=0.2b 同口径）。
            # armature=0 时 Y1 等效惯量仅连杆 ~0.003，库仑摩擦+implicitfast
            # 在 1ms 步长下注入能量 → 22Hz 极限环发散（首跑实证）。
            J_load = (0.01, 0.026, 0.008, 0.005)[k]
            arm = 0.25 * J_load if jn in ("Y1", "Y2") else 0.0
            damp = pj["ff_b"] * (1.2 if jn in ("Y1", "Y2") else 1.0)
            chain[leg].append(dict(
                name=jn, joint=j, child=j.find("child").get("link"),
                qmin=math.radians(pj["joint_position_min_deg"]),
                qmax=math.radians(pj["joint_position_max_deg"]),
                b=damp, Fc=pj["ff_Fc"] * min(1.0, 0.01 / db),
                arm=arm))
            meta_eq.append(dict(leg=leg, joint=jn,
                                b=pj["ff_b"],
                                Fc=pj["ff_Fc"] * min(1.0, 0.01 / db),
                                qmin=math.radians(pj["joint_position_min_deg"]),
                                qmax=math.radians(pj["joint_position_max_deg"])))

    # ── 共线口径（用户确认）：URDF 字面即共线——Y2 原点侧偏 (±0.07) 在
    # x，Y2 z 分量 −0.10391 与 H −0.129 同沿 −z 共线 → tip 相对 P2 轴
    # 恒为 (±0.07, 0, −0.23291)（H 沿 Y2 轴，Y2 旋转不动 tip）。等效平面
    # 几何 D1=70、L4=103.91+129=232.91、La=√(L4²+D1²)、ε=atan2(D1,L4)，
    # 与 urdfGeometry 完全一致（早期 sqrt(103.91²+129²) 是误读，已纠正）。
    # B 链侧偏镜像修正：俯仰轴统一 (0,−1,0)（两腿同式，s→+x_world）后，
    # 控制系零位 s=+D1 要求两腿 tip 世界侧偏同为 +x。URDF 字面 B 侧偏
    # −x（配 B 原镜像轴 (0,+1,0)）→ 这里把 B 的 Y2 x 侧偏翻成 +x。
    # A 保持字面。Y2 轴仍沿 z、tip 在轴上（Y2 旋转不动 tip）。
    h_off = {}
    y2_fix = {}
    for leg in ("A", "B"):
        jh = joints["J_%s_H" % leg]
        jy2 = joints["J_%s_Y2" % leg]
        ho = vec(jh.find("origin").get("xyz"))
        yo = vec(jy2.find("origin").get("xyz"))
        if leg == "B":
            yo[0] = -yo[0]
        y2_fix[leg] = yo
        h_off[leg] = ho

    def inertial_of(name):
        l = links[name]
        i = l.find("inertial")
        o = i.find("origin")
        com = vec(o.get("xyz"))
        rpy = vec(o.get("rpy")) if o.get("rpy") else [0, 0, 0]
        m = float(i.find("mass").get("value"))
        it = i.find("inertia")
        I = [[float(it.get("ixx")), float(it.get("ixy")), float(it.get("ixz"))],
             [float(it.get("ixy")), float(it.get("iyy")), float(it.get("iyz"))],
             [float(it.get("ixz")), float(it.get("iyz")), float(it.get("izz"))]]
        return m, com, rpy, I

    def inertial_tag(name, indent):
        m, com, rpy, I = inertial_of(name)
        R = rpy_matrix(*rpy)
        # MuJoCo inertial 系取惯性主轴（diag）：URDF I 已近对角（SolidWorks
        # 质心主轴系）。把完整 I 旋到 body 系再取 diag + 残余非对角用
        # fullinertia 保留 —— MuJoCo 支持 fullinertia（ixx iyy izz ixy ixz iyz）。
        Ib = mat_mul(mat_mul(R, I), mat_t(R))
        return ('%s<inertial pos="%s" mass="%.9g" '
                'fullinertia="%.9g %.9g %.9g %.9g %.9g %.9g"/>'
                % (indent, fmt(com), m,
                   Ib[0][0], Ib[1][1], Ib[2][2], Ib[0][1], Ib[0][2], Ib[1][2]))

    out = []
    w = out.append
    w('<mujoco model="walker_urdf">')
    w('  <!-- 由 tools/gen_mjcf_urdf.py 生成，勿手改；源=%s -->' % Path(args.urdf).name)
    w('  <compiler angle="radian" autolimits="true"/>')
    w('  <option timestep="0.001" gravity="0 0 -9.81" integrator="implicitfast"/>')
    w('  <visual><global offwidth="1280" offheight="720"/>'
      '<headlight diffuse="0.6 0.6 0.6" ambient="0.3 0.3 0.3"/></visual>')
    w('  <default>')
    w('    <joint armature="0" limited="true"/>')
    w('    <geom contype="0" conaffinity="0" density="0"/>')
    w('    <equality solref="0.002 1" solimp="0.99 0.999 0.0001"/>')
    w('  </default>')
    w('  <asset>')
    w('    <material name="legA" rgba="0.25 0.55 0.9 1"/>')
    w('    <material name="legB" rgba="0.9 0.55 0.25 1"/>')
    w('    <material name="rail" rgba="0.55 0.55 0.55 1"/>')
    w('    <material name="anchor" rgba="0.2 0.8 0.3 1"/>')
    # 真实 URDF 的 STL（用户要"真实 urdf"）：只作渲染，density=0 不带质量，
    # 碰撞位全 0。物理仍由下面的 capsule/惯量承担，所以标定口径完全不变。
    _mesh_rel = "../URDF/行进系统-投产版-urdf/meshes"
    for _nm in ("base_link", "L_M",
                "L_A_Y1", "L_A_P1", "L_A_P2", "L_A_Y2", "L_A_H",
                "L_B_Y1", "L_B_P1", "L_B_P2", "L_B_Y2", "L_B_H"):
        w('    <mesh name="%s" file="%s/%s.STL"/>' % (_nm, _mesh_rel, _nm))
    w('  </asset>')
    w('  <worldbody>')
    w('    <light pos="0 -1.5 2" dir="0 0.5 -1"/>')
    # 轨道沿世界 x（前进 +x），高度 = 机体下方 z_rail（髋 Y1 轴在 z=−0.03，
    # 控制系 z 自 Y1 轴起算 → tip 世界 z=−0.03−0.580=−0.610）。
    # 方向链（已数值验证）：P 轴 ±y → 摆动平面 x-z；控制系 f.y=−s，
    # 世界映射 x_world=−y_ctrl=s → 支撑相 s:+S→−S、足端锚定 → 机体 +x。
    z_rail_world = -0.580 - 0.030
    rail_range = 3.0
    w('    <geom name="floor" type="plane" size="4 4 0.05" pos="0 0 -0.90"'
      ' rgba="0.85 0.85 0.85 1" contype="0" conaffinity="0"/>')
    w('    <geom name="rail" type="capsule" fromto="%.3f 0 %.3f %.3f 0 %.3f"'
      ' size="0.008" material="rail"/>'
      % (-rail_range, z_rail_world, rail_range, z_rail_world))

    # ── 板（用户 12-07 21:2x 指定方向）──────────────────────────────────
    #   长 1.0 m  ∥ x   ／  厚 25 mm ∥ y   ／  高 0.20 m ∥ z
    #   ⇒ 竖直放置，两个大面朝 ±y；手爪从前后夹住 25 mm 的那一侧。
    #   板顶放在足端（rail 高度）下方 20 mm，让手指跨过板上边缘
    #   （手爪实体从掌心 site 再往下延伸 56 mm）。
    #   contype/conaffinity=0：整机按无碰撞处理（用户要求"排除所有碰撞"），
    #   抓持完全由 connect 等式约束承担。
    BOARD_L, BOARD_T, BOARD_H = 5.00, 0.025, 0.20   # 长 5 m：够 3 个周期
    # 板顶 = 支撑相的实际足端高度。用日志 FK 实测：A_tip 均值 −0.6086
    # （范围 −0.6116~−0.6040）、B_tip −0.6113，正好就是 z_rail_world。
    # 注意 q=0 的链长是 −0.64991，但步态中腿是弯的、抬高约 40 mm —— 所以
    # 只能用**支撑相实测值**，不能拿 q=0 的链长。
    board_top = z_rail_world
    w('    <geom name="board" type="box" size="%.4f %.4f %.4f" pos="%.4f 0 %.4f"'
      ' rgba="0.35 0.55 0.30 1" contype="0" conaffinity="0"/>'
      % (BOARD_L / 2, BOARD_T / 2, BOARD_H / 2, 0.90, board_top - BOARD_H / 2))
    w('    <body name="base" pos="0 0 0">')
    # 浮动基座：slide 沿世界 +x（前进方向为正读数，与 calibrated 同）。
    # armature=吊装滑车等效质量（URDF base+L_M 真质量仅 0.366kg，太轻
    # 会被锚点约束数值拖动；取 4kg 与 calibrated 同口径，辨识后替换）。
    base_m = 4.0
    w('      <joint name="base_x" type="slide" axis="1 0 0"'
      ' range="%.3f %.3f" armature="%.3f" damping="0" frictionloss="0"/>'
      % (-rail_range, rail_range, base_m))
    w(inertial_tag("base_link", "      "))
    w('      <geom name="base_vis" type="mesh" mesh="base_link" density="0"'
      ' contype="0" conaffinity="0" group="1"/>')
    w('      <geom name="base_box" type="box" size="0.09 0.09 0.015"'
      ' pos="0 0 -0.005" rgba="0.3 0.3 0.35 1"/>')
    # J_M：保留自由度（nq=9 契约）但锁 0（用户：底盘全程 0 位）
    jm = joints["J_M"]
    jm_xyz = vec(jm.find("origin").get("xyz"))
    w('      <body name="L_M" pos="%s">' % fmt(jm_xyz))
    # MuJoCo 不允许 range[0]==range[1]；用 ±1e-4 rad（±0.006°）微限位
    # + 大阻尼等效锁死（无执行器驱动，恒 0 位）
    w('        <joint name="J_M" type="hinge" axis="0 0 1"'
      ' range="-0.0001 0.0001" armature="0.01" damping="10"/>')
    w(inertial_tag("L_M", "        "))
    w('        <geom name="lm_vis" type="mesh" mesh="L_M" density="0"'
      ' contype="0" conaffinity="0" group="1"/>')
    w('        <geom name="lm_box" type="box" size="0.24 0.03 0.01"'
      ' pos="0 0 -0.027" rgba="0.35 0.35 0.4 1"/>')

    for leg in ("A", "B"):
        mat = "legA" if leg == "A" else "legB"
        indent = "        "
        # qpos≡控制约定的轴向（与 rigid_model_abi sy1/sy2 一致）
        sy1 = -1.0 if leg == "A" else 1.0
        sy2 = 1.0 if leg == "A" else -1.0
        ctrl_axis = {"Y1": [0.0, 0.0, sy1],
                     "Y2": [0.0, 0.0, sy2]}
        for k, e in enumerate(chain[leg]):
            j = e["joint"]
            o = j.find("origin")
            xyz = y2_fix[leg] if e["name"] == "Y2" else vec(o.get("xyz"))
            if e["name"] in ("P1", "P2"):
                # 摆动平面须为 x-z（轨道沿 x）；URDF 原轴 ±y 给的是
                # y-z 平面（错误）。calibrated 链沿 +z 用 (1,0,0) 得
                # s→−y；本链沿 −z，用 (−1,0,0) 得 s→+x（两腿同式）。
                axis = [0.0, -1.0, 0.0]
            else:
                axis = ctrl_axis.get(e["name"], vec(j.find("axis").get("xyz")))
            w('%s<body name="L_%s_%s" pos="%s">' % (indent, leg, e["name"], fmt(xyz)))
            indent += "  "
            w('%s<joint name="%s_%s" type="hinge" axis="%s" range="%.4f %.4f"'
              ' armature="%.6f" damping="%.6f" frictionloss="%.6f"/>'
              % (indent, leg, e["name"], fmt(axis), e["qmin"], e["qmax"],
                 e["arm"], e["b"], e["Fc"]))
            w(inertial_tag(e["child"], indent))
            # 可视化几何：沿 −z 的 capsule 覆盖到下一关节（最后一节到 tip）
            if k < 3:
                nxt = vec(chain[leg][k + 1]["joint"].find("origin").get("xyz"))
            else:
                nxt = h_off[leg]
            r = 0.022 if e["name"] in ("P1",) else 0.016
            # 真实 STL：density=0、无碰撞、group=1（渲染）
            w('%s<geom name="%s_vis" type="mesh" mesh="%s" density="0"'
              ' contype="0" conaffinity="0" group="1"/>'
              % (indent, e["child"], e["child"]))
            # capsule 仅作长度参考，挪到 group=2（渲染时关掉）
            w('%s<geom name="%s_l%d" type="capsule" fromto="0 0 0 %s"'
              ' size="%.3f" material="%s" group="2"/>'
              % (indent, leg, k, fmt(nxt), r, mat))
            if k == 3:
                w('%s<site name="%s_tip" pos="%s" size="0.012"'
                  ' rgba="1 0.2 0.2 1"/>' % (indent, leg, fmt(h_off[leg])))
                # H link（手爪）质量并入（fixed 关节 → 直接同 body 惯性需
                # 合并；H 质量 0.00048kg 可忽略，但为忠实保留：加小球）
                mh, com_h, _, _ = inertial_of("L_%s_H" % leg)
                hp = [h_off[leg][i] + com_h[i] for i in range(3)]
                w('%s<geom name="%s_hand" type="sphere" size="0.01" pos="%s"'
                  ' mass="%.9g" rgba="0.2 0.8 0.3 1" group="2"/>'
                  % (indent, leg, fmt(hp), mh))
        for _ in range(4):
            indent = indent[:-2]
            w('%s</body>' % indent)
    w('      </body>')
    w('    </body>')

    # mocap 初始 pos = qpos0（全零位）末端世界位置：
    # tip = 髋 xyz + 链累计。A: x=+0.225+0.07=0.295, z=−0.011−0.019−0.13
    #      −0.257−0.10391−0.129=−0.64991；y=0。B: x=−0.295。
    # 注意：tip 的 x=±0.295 ≠ 髋 ±0.225（Y2 侧偏 70mm 沿 x）——但平面 FK
    # 的 s 从髋起算，D1=70 已折进 La/eps；q=0 时 s=0 → tip 应在髋正下方。
    # 矛盾？URDF Y2 关节原点 (0.07,0,−0.10391)，H 再 (0,0,−0.129)：
    # tip x=0.295。而 urdfGeometry 平面 FK q=0 → s=0（tip 在髋系 y=0）。
    # 两者差 70mm —— 平面近似把 Y2 侧偏折进 eps 后零位 tip 不在髋正下方！
    # 实测（/tmp FK 对照）残差 <1e-12 是在控制系投影意义上：s 定义为
    # 沿轨道方向偏移，D1 侧偏沿 x_urdf（= 控制 −y = 轨道方向！）。
    # 即 URDF 的 x_urdf 侧偏在轨道平面内 —— 平面 FK 的 −y_ctrl=x_urdf。
    # q=0 时 tip 轨道向偏移 = ±0.07（A +x_urdf → −y_world 前方 70mm）。
    # 两爪世界 y：A −(0.225+0.07)=−0.295、B +0.295 → 间距 590mm ≠ 450！
    # 用户口径 450mm 是"爪间距"，需两腿 P 关节微屈使爪尖收拢 —— 由
    # 后端 start 用 IK 摆放（见 mujoco_backend urdf 分支），MJCF qpos0
    # 保持零位（connect 编译对齐用零位 tip）。
    # y2_fix 后 B 零位 tip x = −0.225+0.07 = −0.155（与 A 镜像不对称，
    # 侧偏同向 +x）。connect 编译锚点由 mocap pos 与 body2 零位位姿差
    # 推出，mocap 必须放真实零位 tip，否则锚点偏 2·D1 → 激活瞬间
    # 约束残差 0.14m 产生万牛级冲击（实测首拍 v=−4.5rad/s 速度门误杀）。
    tipA = [0.295, 0.0, -0.64991]
    tipB = [-0.155, 0.0, -0.64991]
    for leg, tip in (("A", tipA), ("B", tipB)):
        w('    <body name="%s_grip" mocap="true" pos="%s">' % (leg, fmt(tip)))
        w('      <geom type="sphere" size="0.014" material="anchor"/>')
        w('    </body>')
    w('  </worldbody>')

    w('  <actuator>')
    for leg in ("A", "B"):
        for jn in ("Y1", "P1", "P2", "Y2"):
            w('    <motor name="m_%s_%s" joint="%s_%s" gear="1" ctrlrange="-30 30"'
              ' forcerange="-30 30"/>' % (leg, jn, leg, jn))
    w('  </actuator>')

    w('  <equality>')
    for leg in ("A", "B"):
        w('    <connect name="w_%s_grip" body1="%s_grip" body2="L_%s_Y2"'
          ' anchor="0 0 0" active="false"/>' % (leg, leg, leg))
    w('  </equality>')
    w('</mujoco>')

    Path(args.out).write_text("\n".join(out) + "\n")
    print("written:", args.out)

    # ── 控制约定 URDF（Pinocchio 用，与 MJCF qpos 同一约定）──
    # B 腿字面 URDF P 轴 (0,+1,0)（镜像），MJCF/控制统一 (0,−1,0)；
    # 直传 q_ctrl 会让 Pinocchio 在镜像位形算重力（B_P1 −0.4227 vs
    # qfrc_bias −0.4884）。这里把 B P1/P2 轴翻成 (0,−1,0)、B Y2 侧偏
    # x 翻成 +0.07，与 MJCF 逐轴一致；mesh 替换为等质量 box（Pinocchio
    # 动力学只用 inertial，避免 package:// 解析依赖）。
    ctrl_tree = ET.parse(args.urdf).getroot()
    ctrl_joints = {j.get("name"): j for j in ctrl_tree.findall("joint")}
    for jn in ("J_B_P1", "J_B_P2"):
        ctrl_joints[jn].find("axis").set("xyz", "0 -1 0")
    yo = ctrl_joints["J_B_Y2"].find("origin")
    xyz = yo.get("xyz").split()
    xyz[0] = repr(-float(xyz[0]))
    yo.set("xyz", " ".join(xyz))
    for l in ctrl_tree.findall("link"):
        inert = l.find("inertial")
        for vis in list(l.findall("visual")) + list(l.findall("collision")):
            l.remove(vis)
        if inert is None:
            continue
        m = float(inert.find("mass").get("value"))
        col = ET.SubElement(l, "collision")
        ET.SubElement(col, "origin", xyz="0 0 0", rpy="0 0 0")
        g = ET.SubElement(col, "geometry")
        ET.SubElement(g, "box", size="0.01 0.01 0.01")
    ctrl_path = Path(args.out).with_suffix(".ctrl.urdf")
    ET.ElementTree(ctrl_tree).write(ctrl_path, encoding="utf-8",
                                    xml_declaration=True)
    print("written:", ctrl_path)

    meta = dict(source=str(args.urdf), z_rail_world=z_rail_world,
                ctrl_urdf=str(ctrl_path),
                tip0={"A": tipA, "B": tipB}, eq=meta_eq)
    mp = Path(args.out).with_suffix(".meta.json")
    mp.write_text(json.dumps(meta, indent=1, ensure_ascii=False))
    print("written:", mp)


if __name__ == "__main__":
    main()