# MuJoCo 仿真验证报告 —— 三模块下位机连续步态（B25 最终版）

- 项目：`Walking_System_test1206`（未修改 Walking_System 任何现有文件）
- 控制架构：GaitSolver → DynSolver → MitCtl，200Hz，PT 帧 kp/kd/desPos/desSpeed 全 0、只发 desTorque（纯力矩口径）
- 仿真后端：MuJoCo 3.3.5，1ms 物理步长 × 5 子步/控制拍；P 关节齿隙双质量混合模型、经验重力前馈补偿、手爪 mocap 等式约束锚定
- 验收结论：**V1/V2 × z520/z530 三周期连续步态全部 0 fault / 0 overrun；V2 z530 前进 1.1292 m（0.376 m/周期），达到连续步态可行性判据**

---

## 1. 验证配置与运行方式

| 配置 | 速度档 | 导轨高度 | 周期 Tc | 模型 |
|---|---|---|---|---|
| V1 z520 | 80 mm/s | 520 mm | 6.600 s | models/walker_simple.xml |
| V2 z520 | 150 mm/s | 520 mm | 3.933 s | models/walker_simple.xml |
| V2 z530 | 150 mm/s | 530 mm | 3.933 s | models/walker_z530.xml |

```bash
cmake --build build -j4
./build/bin/ws_tests                                             # 单元/集成测试
timeout 240 ./build/bin/ws_walk --backend mujoco --speed 2 --fast --cycles 3 \
    --mj-model models/walker_z530.xml --z-rail 530 --log logs/mj_v2_B25.csv
# 交互观测（约 30Hz 抽帧渲染，不占控制预算）：
DISPLAY=:0 ./build/bin/ws_walk --backend mujoco --speed 2 --cycles 3 \
    --mj-model models/walker_z530.xml --z-rail 530 --viewer --log logs/run.csv
# 离线回放渲染（无头 EGL）：
MUJOCO_GL=egl python3 tools/render_replay.py --log logs/mj_v2_B25.csv \
    --model models/walker_z530.xml --out videos/v2_B25.mp4 --frames
```

MuJoCo 后端关键建模（`src/mujoco/mujoco_backend.cpp`）：

- **齿隙**：P 关节 gap ≥ 背隙宽 + 迟滞判啮合；啮合期并入等效 Jm=0.25J / bm=0.2b，空程电机侧隐式积分，撞齿完全非弹性动量合并 —— 与 Sim 后端双质量模型同口径。
- **反馈**：延迟队列，enc_q 为负载角（MPT 关节端口径）；Y 关节电机 sign 换算 + 低通。
- **手爪**：换向 settle 0.35 s + close/open 0.30 s；确认边沿 `mj_forward` + mocap 锚点钉到 site 位置，`eq_active` 随 grip==Closed 切换。
- **机身**：沿 x 导轨滑动（方案 B），base_x/base_v 为真值日志列。

## 2. 最终验收数据（B25：重夹门控 + 重叠豁免）

| 日志 | 时长 | fault | overrun | 冻结拍 | hold 次数 | 3 周期前进 | max q6 |
|---|---|---|---|---|---|---|---|
| mj_v1_B25（V1 z520） | 23.11 s | 0 | 0 | 661 | 11 | **1.5512 m** | 45.59° |
| mj_v2_z520_B25 | 16.30 s | 0 | 0 | 901 | 12 | **1.1208 m** | 40.95° |
| mj_v2_B25（V2 z530） | 16.30 s | 0 | 0 | 901 | 12 | **1.1292 m** | 36.37° |
| mj_v2_B25b（复现） | 与 mj_v2_B25 **3262 拍逐拍零差异** | | | | | | |

- V2 z530 周期边界 t ≈ 4.830 / 9.665 / 14.800 s，每周期前进 ≈ 0.376 m。
- 确定性：同参数重跑逐拍零差异（B25 vs B25b、本次收尾复跑三方一致），仿真无隐藏随机源。

![三配置前进汇总](figures/fig5_summary.png)

![V2 z530 前进曲线](figures/fig1_base_x.png)

### 2.1 与 B19 基线对比

| 配置 | B19（无门控） | B25（最终） | 变化 |
|---|---|---|---|
| V1 z520 | 1.5636 m | 1.5512 m | −0.8%（门控良性代价） |
| V2 z520 | 0.6376 m | 1.1208 m | **+75.8%** |
| V2 z530 | 0.6324 m | 1.1292 m | **+78.6%** |

B19 的 V2 每周期只前进 ~0.21 m：重夹时机落在足端仍在高速回摆的窗口，夹持瞬间把畸变位形固化进锚点，锚点拖退机身。B25 用两条规则修复（见 §3）。

## 3. 两项关键设计及其证据

### 3.1 重夹门控（gait_solver.cpp 飞行末段）

窗末重夹不再按名义时序无条件执行，而是按**实测 FK 足端状态**放行：

- 实测足端 vs nominalFoot 误差 < 20 mm **且** Σv² < 1.0 → Close；
- 否则 Hold（保持开爪，等足端收敛）；
- 窗末 t ≥ Tc − 0.05 s **无条件放行 Close**（不冻结）——B23/B24 的实验证明窗末死等会死锁；
- 反馈无效（!fb_valid）退化为名义时序。

### 3.2 治理器豁免（dyn_solver.cpp）

`overlap = support[0] && support[1]; swing = !support[leg] || overlap` ——
**摆动腿与双支撑重叠期不计 clip_streak**。冻结根因：重叠期两 mocap 锚点过约束浮动基座 + 畸变锚点拖退，误差治理器在摆动腿上误触发 hold。豁免后冻结拍 961 → 901，且每次冻结不再破坏前进节奏。

![冻结事件对比](figures/fig2_freeze.png)

### 3.3 B26 证伪（为什么不保留 Closing）

B26 尝试"冻结期不打断 Closing"：结果 base 1.095 m < B25 1.129 m，锚点 y 偏轨 −212/−221 mm —— 冻结期保持 Close 会把畸变位形固化进锚点。换向静默重来（多耗 0.3 s）反而给足端更优的重夹时机。**保留简单规则：冻结期 grip_cmd = support ? Close : Open。**

## 4. 安全门与力矩包络

实发力矩 tm_sent 全部 ≤ PT 钳位 T_clamp（Y=3.3 Nm，P=13.5 Nm）。DynSolver 指令尖峰（如 A_P1 指令 115.7 Nm）被安全门钳位吸收，MJ 三周期共 348 拍饱和（Y 回摆峰速附近为主），无 fault。

![力矩包络](figures/fig4_torque.png)

> 注意：MJ 中 tau_cmd 尖峰远大于 Sim（Sim max 11.35 Nm），因为 MJ 锚点约束/齿隙撞齿会瞬时产生大跟踪误差，PID 输出尖峰后被钳位。这是"指令-钳位"分层设计按预期工作的证据，而非控制器缺陷。

## 5. Sim vs MuJoCo 对照

![Sim vs MJ 关节轨迹](figures/fig3_sim_vs_mj.png)

| 项 | Sim 后端 | MuJoCo 后端 | 解释 |
|---|---|---|---|
| 关节包络 | q0 ±52°，q6 ≤46° | q0 ±52°，q6 ≤36~41° | 一致；MJ 因冻结略保守 |
| 周期推进 | 无冻结干扰（301 拍为起动段） | 冻结 901 拍（锚点物理） | Sim 无锚点约束，不产生拖退误差 |
| 故障/hold | 0 / 0 | 0 / 12 次 | MJ hold 全部被冻结-释放机制吸收 |
| 逐拍轨迹 | — | q0 mean Δ≈42°（相位错位） | **冻结使两者相位历程不同，逐拍不可比；包络/峰速/周期数才是对照口径** |
| 控制律一致性 | Sim V1/V2 与门控改造前逐拍零差异（仅 grip 列 Close 推迟 0.3 s） | | 证明 B25 改动只影响手爪时序与 MJ 物理交互，未动控制律 |

结论：Sim 验证**控制律与步态逻辑正确性**，MJ 验证**含锚点/齿隙/重力的物理可行性**，两者互补且都通过。

## 6. 单元测试（ws_tests，ALL PASS）

- IK/FK 闭环：4816 可达点，最大残差 1.4e-13 mm；
- V1/V2/V3 峰速表 8 匹配（82.6 / 212.0 / 220.3 °/s）；
- 手爪窗断言按门控语义更新（窗末放行、门控 Hold 合法）；
- 闭环 Sim V1：max|e|=1.46°，0 fault/hold/sat；V2：max|e|=3.49°，29 拍轻微钳位，0 fault/hold。

## 7. 视频与关键帧

| 文件 | 内容 |
|---|---|
| videos/v1_B25.mp4 | V1 z520 三周期（1156 帧，t=23.1 s） |
| videos/v2_B25.mp4 | V2 z530 三周期（816 帧，t=16.3 s） |
| videos/v2_z520_B25.mp4 | V2 z520 三周期 |
| videos/v2_B25_cycle_t4.84/9.68/14.80.png | 三个周期边界关键帧 |

渲染工具 `tools/render_replay.py`：读日志 q0..q7/base_x 真值直接写 qpos + mj_forward；grip==Closed 边沿钉 mocap 锚点、eq_active 同步；相机 free 0.95/120/−10，lookat 跟随 base_x；`--fps 50` 抽帧、`--frames` 输出周期关键帧。图表由 `tools/plot_report.py` 从日志一键再生成。

## 8. 结论与遗留

1. **连续步态可行**：三模块 200Hz 纯力矩架构在含齿隙、重力、锚点约束的刚体仿真中完成 V1/V2 三周期连续行走，0 fault，前进距离与步幅设计一致（V2 ~0.376 m/周期）。
2. **实机前遗留**（与 v3.0 方案第 6 章一致）：Real 后端未硬件验证；V2 P1 温升/卸载评估；手爪 ≤0.4 s（V3 前提）需厂家确认；抬升 +z 口径实机确认。
3. **URDF 替换路径已预留**：`tools/gen_mjcf.py --mode full` 接收用户提供的 URDF 后重建模型重跑全套回归即可，控制侧代码零改动。