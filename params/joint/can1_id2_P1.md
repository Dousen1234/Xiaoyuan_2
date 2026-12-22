# P1（can1 / ID 2）前馈参数记录
- 测定时间：2026-12-01 20:16:38
- 通道 / 电机 ID：`can1` / `2`
- 关节端外环：kp = 180.0 Nm/rad，kd = 10.0 Nm·s/rad
- 数据来源：`data_logger/measurements/p_joint_mit_test_log_P1.csv`，轨迹 `data_logger/trajectories/p_joint_trajectory_P1.csv`

## 测定结果

| 常数 | 值 | 单位 | 含义 |
|---|---|---|---|
| ff_A | +0.4637657710 | Nm | 重力 cos 分量 |
| ff_B | +7.5171297457 | Nm | 重力 sin 分量 |
| ff_C | -0.0408539245 | Nm | 重力常数分量 |
| ff_Fc | +4.1190887643 | Nm | 库仑摩擦 |
| ff_b | +4.2374723486 | Nm·s/rad | 粘滞阻尼 |

前馈模型：

```
tau_ff(q, v) = ff_A*cos(q) + ff_B*sin(q) + ff_C + ff_Fc*sign(v) + ff_b*v
（|v| < ff_velocity_deadband(0.005 rad/s) 时 sign(v) 取 0）
```

## 拟合质量

| 指标 | 值 |
|---|---|
| rms_G | 0.17838969846606 Nm |
| rms_F | 0.1405998148456562 Nm |
| 分箱 / 平台 | 30 / 6 |
| 样点 / 时长 | 34620 / 173.095049489 s |
| PD 律校验残差 | 6.900606939283562e-08 Nm（应接近 0） |

## 怎么填进源码

打开 `tools/leg/p_joint_mit_test_P1.cpp`，把第 **157~161** 行整段替换为下面 5 行（也可以直接用 UI 上方「源码参数小工具」一键写入）：

```cpp
    constexpr double ff_A  = +0.4637657709809397;  // 重力 cos 分量 (Nm)
    constexpr double ff_B  = +7.517129745731308;  // 重力 sin 分量 (Nm)
    constexpr double ff_C  = -0.04085392452235844;  // 重力常数分量 (Nm)
    constexpr double ff_Fc = +4.119088764338116;  // 库仑摩擦 (Nm)
    constexpr double ff_b  = +4.237472348608905;  // 粘滞阻尼 (Nm·s/rad)
```

行号对照：ff_A→L157, ff_B→L158, ff_C→L159, ff_Fc→L160, ff_b→L161

替换后重新编译：

```bash
cmake --build build -j
```

## 注意事项

1. 这 5 个常数是**关节本体的物理量**，与轨迹无关；同一台关节重复测定应在误差范围内一致。
2. 更换关节、重新装配、更换减速箱或编码器零点后必须重测。
3. `ff_velocity_deadband`（默认 0.005 rad/s）需与本表的 `ff_Fc` 配套使用；死区太大在换向点会丢库仑补偿。
4. 前馈不改变速度环特性，速度超调仍需单独调 `kd_joint`。
