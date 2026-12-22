# P2（can0 / ID 3）前馈参数记录
- 测定时间：2026-11-26 17:26:21
- 通道 / 电机 ID：`can0` / `3`
- 关节端外环：kp = 120.0 Nm/rad，kd = 7.0 Nm·s/rad
- 数据来源：`Data_logger/measurements/p_joint_mit_test_log_P2.csv`，轨迹 `Data_logger/trajectories/p_joint_trajectory_P2.csv`

## 测定结果

| 常数 | 值 | 单位 | 含义 |
|---|---|---|---|
| ff_A | +0.4251285790 | Nm | 重力 cos 分量 |
| ff_B | +0.5065260589 | Nm | 重力 sin 分量 |
| ff_C | +0.0461278859 | Nm | 重力常数分量 |
| ff_Fc | +2.1218993275 | Nm | 库仑摩擦 |
| ff_b | +4.2274655322 | Nm·s/rad | 粘滞阻尼 |

前馈模型：

```
tau_ff(q, v) = ff_A*cos(q) + ff_B*sin(q) + ff_C + ff_Fc*sign(v) + ff_b*v
（|v| < ff_velocity_deadband(0.005 rad/s) 时 sign(v) 取 0）
```

## 拟合质量

| 指标 | 值 |
|---|---|
| rms_G | 0.06520283782504671 Nm |
| rms_F | 0.02929621995485366 Nm |
| 分箱 / 平台 | 29 / 8 |
| 样点 / 时长 | 45610 / 228.045071888 s |
| PD 律校验残差 | 4.674032236224341e-08 Nm（应接近 0） |

## 怎么填进源码

打开 `tests/p_joint_mit_test_P2.cpp`，把第 **169~173** 行整段替换为下面 5 行（也可以直接用 UI 上方「源码参数小工具」一键写入）：

```cpp
    constexpr double ff_A  = +0.4251285789706071;  // 重力 cos 分量 (Nm)
    constexpr double ff_B  = +0.5065260589254004;  // 重力 sin 分量 (Nm)
    constexpr double ff_C  = +0.04612788594670013;  // 重力常数分量 (Nm)
    constexpr double ff_Fc = +2.121899327504503;  // 库仑摩擦 (Nm)
    constexpr double ff_b  = +4.227465532201684;  // 粘滞阻尼 (Nm·s/rad)
```

行号对照：ff_A→L169, ff_B→L170, ff_C→L171, ff_Fc→L172, ff_b→L173

替换后重新编译：

```bash
cmake --build build -j
```

## 注意事项

1. 这 5 个常数是**关节本体的物理量**，与轨迹无关；同一台关节重复测定应在误差范围内一致。
2. 更换关节、重新装配、更换减速箱或编码器零点后必须重测。
3. `ff_velocity_deadband`（默认 0.005 rad/s）需与本表的 `ff_Fc` 配套使用；死区太大在换向点会丢库仑补偿。
4. 前馈不改变速度环特性，速度超调仍需单独调 `kd_joint`。
