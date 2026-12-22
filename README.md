# Walking_System_test1206 —— 三模块下位机连续步态（纯力矩口径）

按《2026-12-06_三模块下位机连续步态实施方案_v3.0》实现的全新独立项目。
**未修改 Walking_System 任何现有文件**；驱动层从原项目拷贝改写（namespace `ws`）。

规格唯一来源：
`/home/sheng/workspaces/Walking_System/information/gait/2026-12-06_三模块下位机连续步态实施方案_v3.0.docx`

## 架构（报告第 2 章）

200Hz 九步流水线，三模块单向数据流 + 反馈反向回流：

```
┌─────────────┐  GaitOut   ┌─────────────┐  DynOut    ┌─────────────┐
│ GaitSolver  │ ─────────→ │  DynSolver  │ ─────────→ │   MitCtl    │
│ 步态计算     │ 相位/角色   │ 动力学解算   │ 纯力矩+hold │ 电机控制律   │
│ 足端/手爪    │ 足端/手爪   │ IK+治理器    │            │ 安全门+PT帧  │
└─────────────┘            └─────────────┘            └─────────────┘
       ↑                                                    │
       └──────────────── State（关节端口径反馈）──────────────┘
```

- **GaitSolver**（报告第 4 章）：任务只在周期边界生效（Freeze/Stop 任意拍切断）；
  相位以时间推进为主，反馈只作守卫（先夹后松 / hold_request 冻结）。
  支撑相足端匀速退行；飞行相**全程 Tfly 五次多项式回摆 + sin² 抬升**（4.3 节，
  Tfly=Tfix−Thand，手爪余量已含在内，无驻留窗）。手爪窗为飞行相两端各 Thand/2。
- **DynSolver**（报告第 5 章）：IK→参考增量限幅（2°/拍）→误差治理器
  （|e|>0.8·e_gate 截断增量，连续 40 拍→hold_request）→PID+摩擦/重力前馈→τ_cmd。
  **对外只有力矩**；q_ref/v_ref/kp/kd 是内部量，不出接口。
- **MitCtl**（报告第 3/5 章）：安全门（限位/速度/电流/力矩/温度/超时/跟踪误差）→
  τ_motor=clamp(sign·τ_cmd/R, ±T_clamp) → **PT 帧 kp/kd/desPos/desSpeed 全 0，
  只发 desTorque** → 反馈分流（P=MPT 关节端外编；Y=电机 sign 换算+低通）。
- **手爪**：真实协议（claw_codec，换向静默 300ms 固件硬门）+ 仿真时序模型；
  GripState 回传作段切换守卫（先夹后松）。

## 目录结构

```
include/ws/        公共头（types/config/kinematics/三模块接口）
src/core/          GaitSolver / DynSolver / MitCtl / 运动学 / 参数装载
src/drivers/       CAN / MIT 协议 / MPT 编码器 / 手爪协议 / json（拷贝改写）
src/sim/           仿真后端：隐式摩擦单质量 + P 齿隙双质量 + 反馈延迟 + 手爪时序
src/mujoco/        MuJoCo 后端：1ms×5 子步 + 齿隙混合模型 + mocap 手爪锚定 + GLFW viewer
src/real/          真实后端：CAN×2 + RS485 编码器 + 手爪（未硬件验证）
src/app/main.cpp   200Hz 主循环（clock_nanosleep 绝对时刻 / --fast 逻辑钟）
params/            关节参数（实测辨识值）+ DH
models/            MuJoCo 场景（gen_mjcf*.py 生成，勿手改）：walker_simple(z520)/walker_z530/
                   walker_urdf.xml + .ctrl.urdf（URDF 真几何 + Pinocchio 控制约定 URDF）+ .meta.json
tools/             gen_mjcf.py / gen_mjcf_urdf.py（建模）/ render_replay.py（回放渲染）/ plot_report.py
URDF/              用户提供的行进系统 URDF（几何/限位真值；质心/惯量为 SolidWorks 值，待辨识）
information/       MuJoCo 仿真验证报告_B25.md + figures/
videos/            三配置回放视频 + 周期关键帧
tests/             单元/集成测试（无框架）
```

## 构建与运行

```bash
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j8
./build/bin/ws_tests                                   # 全部测试
./build/bin/ws_walk --backend sim --speed 1 --fast --cycles 3 --log logs/run.csv
./build/bin/ws_walk --backend real --speed 1 --rt      # 实机（需 CAN/RS485 权限）

# MuJoCo 物理仿真（含齿隙/重力/手爪锚点约束）
./build/bin/ws_walk --backend mujoco --speed 2 --fast --cycles 3 \
    --mj-model models/walker_z530.xml --z-rail 530 --log logs/mj_v2.csv
DISPLAY=:0 ./build/bin/ws_walk --backend mujoco --speed 2 --cycles 3 --viewer ...  # 交互窗口

# 离线回放渲染（日志真值 → 视频/周期关键帧；需 imageio，无头 EGL）
MUJOCO_GL=egl python3 tools/render_replay.py --log logs/mj_v2_B25.csv \
    --model models/walker_z530.xml --out videos/v2_B25.mp4 --frames
python3 tools/plot_report.py                           # 报告图表再生成
```

`--viewer` 约 30Hz 抽帧渲染且关 vsync，不挤占 5ms 控制预算（实时实测 3 周期仅 1 拍超时）。

速度档：V1（80mm/s，默认）/ V2（150mm/s）/ V3（250mm/s，需三前提确认：
手爪≤0.4s + 卸载≥80% + 前馈精度，`v3_prerequisites_met`，否则 configure 拒绝）。

## 验证状态

| 项目 | 结果 |
|---|---|
| 编译 | 零警告（-Wall -Wextra） |
| IK/FK 闭环 | 4816 可达点，最大残差 1.4e-13 mm |
| V1/V2/V3 设计点 | Tfix/Tfly/Tc/D 与表 3 一致；Y1 峰速 82.6/212.0/220.3°/s 与表 8 一致 |
| 飞行相轨迹 | 全程 s5 单调、端点精确、无驻留窗；手爪窗/双支撑重叠=Thand 断言通过 |
| V1 全闭环仿真 3 周期 | 零故障、零 hold、零饱和，max\|e\|=1.46° |
| V2 全闭环仿真 3 周期 | 零故障、零 hold，max\|e\|=3.49°；B-Y1 回摆峰速附近 29 拍轻微钳位（3.35 vs 3.3Nm，1.5%） |
| Real 后端 | **未硬件验证**（无设备），协议/时序按实测参数实现 |
| MuJoCo V1 z520 三周期 | 0 fault/overrun，前进 1.5512 m |
| MuJoCo V2 z520 / z530 三周期 | 0 fault/overrun，前进 1.1208 / **1.1292 m**（0.376 m/周期）；重跑逐拍零差异 |

MuJoCo 验证详情（B25 重夹门控 + 重叠豁免设计、B26 证伪、Sim vs MJ 对照、视频）见
[information/MuJoCo仿真验证报告_B25.md](information/MuJoCo仿真验证报告_B25.md)。

## URDF 尺蠖直线步态（--dyn-model urdf）

用户提供行进系统 URDF 后的新路径，与旧路径共存（默认 empirical，B25 基线逐位回归零差异）：

```bash
# 依赖：third_party/pyenv（python3.12 venv + pip install pinocchio==4.1，cmeel Boost 1.90
# 经 dlopen RTLD_LOCAL 隔离，不入 git；缺失时 CMake 自动禁用 rigid 库）
python3 tools/gen_mjcf_urdf.py        # 生成 walker_urdf.xml + .ctrl.urdf + .meta.json
./build/bin/ws_walk --backend mujoco --dyn-model urdf \
  --urdf "URDF/行进系统-投产版-urdf/urdf/行进系统-投产版-urdf.urdf" \
  --speed 2 --fast --cycles 3 --log logs/urdf.csv
```

- **步态**：尺蠖直线（inchworm）——x≡0、Y1≡0，沿 −y 轨道；支撑 +S→−S 匀速、
  飞行 s5 回摆 + sin² 抬升（朝机体 −z）。锁定设计点 z=580/y=0/S=175/v=80/lift=5/Thand=1。
  Tfix=4.375/Tfly=3.375/Tc=7.75s；手爪替身 grip_hold：飞行相两端各 0.5s 全关节保持窗
  （每周期 4 窗 → 墙钟周期 9.75s），不发爪指令。
- **动力学**：Pinocchio g(q_ref) 多体耦合重力前馈替换经验 ff_A/B/C；摩擦 ff_Fc/ff_b 保留。
  装载 **.ctrl.urdf**（控制约定：B P 轴翻 (0,−1,0)、B Y2 侧偏 +x，与 MJCF qpos 逐轴一致；
  字面 URDF 的 B 镜像轴直传会在镜像位形算重力）。已对照 MuJoCo qfrc_bias 逐关节验证（≤4e-4 N·m）。
- **几何**：共线口径 L1=130/L2=257/D1=70/L4=103.91+129=232.91（planar IK，s=−y 带符号可过零）。
- **验证**：3 周期 0 fault/0 hold，前进 1.74m（名义 2.1m，浮动基座滑移损耗）；
  ws_tests 含 planar IK/FK 往返、雅可比过零/数值导数、尺蠖定相/grip_hold 墙钟周期用例。

## 实现过程中的三项关键发现

1. **v_ref 与参考限幅一致性**：ref_max_step 限幅生效时，v_ref 必须取实际差分
   速度 dq/dt，否则 kd·(v_ik−v_fb) 产生巨大力矩导致支撑相饱和。
2. **Y 关节带宽-延迟稳定约束**：速度环开环 ≈ kd/(J·s)·LPF(10Hz)·e^(−s·Td)，
   Td≈10.5ms。kd=3 时被控对象等效惯量需 J≥~0.05 kg·m²，否则相位裕度为负、
   必然极限环振荡。仿真对象 J 取 0.15（裕度 60°）。实机若出现 9~13Hz 抖动，
   优先核查此项（降 kd / 提高反馈率 / 缩短延迟）。
3. **回摆窗规格对齐**：飞行相回摆必须铺满整个 Tfly（表 3：Tfly=Tfix−Thand，
   Thand 只扣一次）。若再扣手爪窗做驻留，V1 峰速升到 179°/s、V2 回摆窗为负
   不可行。s5 端点速度自然趋零，手爪窗内足端低速，夹持滑移风险由低速+守卫兜底。

## 已知限制与注意

- V2 P1 力矩峰值 11.35Nm 短暂超 80% 门（10.8Nm，0.36s/3 周期），钳位 13.5 内；
  实机 V2 需按报告第 6 章做温升与卸载评估。
- 仿真手爪为时序模型（静默 0.35s + 执行 0.3s），V3 的 ≤0.4s 前提需厂家确认。
- 软件 HOLD 不能替代硬件急停（报告 E1-E6 电气保护链）。
- 抬升方向 +z 为 v3.0 勘误后口径，阶段 0 实机需确认（O1）。