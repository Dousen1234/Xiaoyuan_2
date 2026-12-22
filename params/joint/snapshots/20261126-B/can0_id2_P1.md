# P1（can0 / ID 2）前馈参数记录
- 测定时间：2026-11-26 17:33:02
- 通道 / 电机 ID：`can0` / `2`
- 关节端外环：kp = 180.0 Nm/rad，kd = 10.0 Nm·s/rad
- 数据来源：`Data_logger/measurements/p_joint_mit_test_log_P1.csv`，轨迹 `Data_logger/trajectories/p_joint_trajectory_P1.csv`

## 测定结果

| 常数 | 值 | 单位 | 含义 |
|---|---|---|---|
| ff_A | +0.0838730996 | Nm | 重力 cos 分量 |
| ff_B | +4.6415505112 | Nm | 重力 sin 分量 |
| ff_C | +0.1541172818 | Nm | 重力常数分量 |
| ff_Fc | +3.7654437852 | Nm | 库仑摩擦 |
| ff_b | +5.8123679323 | Nm·s/rad | 粘滞阻尼 |

前馈模型：

```
tau_ff(q, v) = ff_A*cos(q) + ff_B*sin(q) + ff_C + ff_Fc*sign(v) + ff_b*v
（|v| < ff_velocity_deadband(0.005 rad/s) 时 sign(v) 取 0）
```

## 拟合质量

| 指标 | 值 |
|---|---|
| rms_G | 0.26625781450038527 Nm |
| rms_F | 0.3868230004968635 Nm |
| 分箱 / 平台 | 30 / 6 |
| 样点 / 时长 | 34620 / 173.09508096500002 s |
| PD 律校验残差 | 6.934100820412798e-08 Nm（应接近 0） |

## 怎么填进源码

打开 `tests/p_joint_mit_test_P1.cpp`，把第 **157~161** 行整段替换为下面 5 行（也可以直接用 UI 上方「源码参数小工具」一键写入）：

```cpp
    constexpr double ff_A  = +0.0838730995850764;  // 重力 cos 分量 (Nm)
    constexpr double ff_B  = +4.641550511244231;  // 重力 sin 分量 (Nm)
    constexpr double ff_C  = +0.1541172817874406;  // 重力常数分量 (Nm)
    constexpr double ff_Fc = +3.765443785193157;  // 库仑摩擦 (Nm)
    constexpr double ff_b  = +5.812367932258071;  // 粘滞阻尼 (Nm·s/rad)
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
