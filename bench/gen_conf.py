#!/usr/bin/env python3
"""由 params/legs_joint_params.json 生成 bench.conf（给 ws_bridge 用）

只做格式转换，不改任何参数；支撑/摆动两套 kp/kd 默认取同一组，
分相整定时改 bench.conf 里的 kp_swing / kd_swing 即可。
"""
from __future__ import annotations

import argparse
import json
import os
import re

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
DEFAULT_PARAMS = os.path.join(ROOT, "params", "legs_joint_params.json")


def load_params(path):
    s = open(path).read()
    s = re.sub(r"^\s*//.*$", "", s, flags=re.M)   # 去行注释
    return json.loads(s)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--params", default=DEFAULT_PARAMS)
    ap.add_argument("--out", default=os.path.join(HERE, "bench.conf"))
    ap.add_argument("--port", type=int, default=45678)
    ap.add_argument("--scenario", default="cushion", choices=["cushion", "bench"],
                    help="sim 模型的惯量/阻尼预设")
    a = ap.parse_args()

    d = load_params(a.params)
    legs = d["legs"][:2]           # 只取 A / B 两条腿

    lines = []
    lines.append("# bench.conf —— 由 gen_conf.py 从 legs_joint_params.json 生成，勿手改结构\n")
    lines.append("# 只改数值即可；改完重启 ws_bridge 生效\n")
    lines.append(f"bind 127.0.0.1\n")
    lines.append(f"port {a.port}\n")
    lines.append("enc_dev /dev/ttyUSB0\n")
    lines.append("enc_baud 2500000\n")
    lines.append("enc_hz 200\n")
    lines.append("track_gate_deg 5.0\n")
    lines.append("\n")

    for leg in legs:
        legname = leg.get("name", "?")
        can = leg.get("can_interface", "can0")
        for j in leg["joints"]:
            jt = j["joint_type"]
            slot = j["motor_id"]
            name = f"{legname}{slot}"
            is_p = (jt == "P")
            kp = float(j["kp_joint"])
            kd = float(j["kd_joint"])
            clamp_motor = float(j.get("max_command_motor_torque_nm", 2.64))
            R = float(j["motor_output_per_joint"])
            clamp_joint = clamp_motor * R
            # sim 用的惯量：P 轴大一档，Y 轴小一档（只影响 sim 的跟手程度，不影响真机）
            # sim 惯量取接近辨识值的量级：A2≈0.42、A3≈0.30、Y 轴≈0.04
            J = {"cushion": 0.35 if is_p else 0.04,
                 "bench": 0.60 if is_p else 0.10}[a.scenario]

            lines.append("[joint]\n")
            lines.append(f"name     {name}\n")
            lines.append(f"can      {can}\n")
            lines.append(f"id       {slot}\n")
            lines.append(f"model    {j['motor_model']}\n")
            lines.append(f"has_enc  {1 if is_p else 0}\n")
            lines.append(f"enc_addr {j.get('encoder_address', 31)}\n")
            lines.append(f"R        {R}\n")
            lines.append(f"sign     {j['joint_to_motor_sign']}\n")
            lines.append(f"enc_dir  {j['encoder_direction']}\n")
            # 支撑相 = 参数文件原值；摆动相默认同值（分相整定时改这两行）
            lines.append(f"kp_sup   {kp}\n")
            lines.append(f"kd_sup   {kd}\n")
            lines.append(f"kp_swing {kp}\n")
            lines.append(f"kd_swing {kd}\n")
            lines.append(f"clamp    {clamp_joint:.3f}\n")
            lines.append(f"qmin     {j['joint_position_min_deg']}\n")
            lines.append(f"qmax     {j['joint_position_max_deg']}\n")
            lines.append(f"ff_A     {j.get('ff_A', 0)}\n")
            lines.append(f"ff_B     {j.get('ff_B', 0)}\n")
            lines.append(f"ff_C     {j.get('ff_C', 0)}\n")
            lines.append(f"ff_Fc    {j.get('ff_Fc', 0)}\n")
            lines.append(f"ff_b     {j.get('ff_b', 0)}\n")
            lines.append(f"J        {J}\n")
            lines.append(f"G        {float(j.get('ff_C', 0)) * 0.0:.4f}\n")   # sim 重力项先用 0
            lines.append("\n")

    open(a.out, "w").write("".join(lines))
    n = sum(1 for ln in lines if ln.startswith("[joint]"))
    print(f"生成 {a.out}：{n} 个关节（{legs[0].get('name')}/{legs[1].get('name')} 腿，{a.scenario} 惯量预设）")


if __name__ == "__main__":
    main()
