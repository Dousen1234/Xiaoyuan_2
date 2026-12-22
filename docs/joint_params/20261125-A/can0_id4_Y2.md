# Y2（can0 / ID 4）前馈参数记录
- 测定时间：2026-11-25 18:53:32
- 通道 / 电机 ID：`can0` / `4`
- 关节端外环：kp = 40.0 Nm/rad，kd = 2.0 Nm·s/rad
- 数据来源：`Data_logger/measurements/y_joint_mit_test_log_Y2.csv`，轨迹 `Data_logger/trajectories/y_joint_trajectory_Y2.csv`

## 测定结果

| 常数 | 值 | 单位 | 含义 |
|---|---|---|---|
| ff_A | +0.1151094098 | Nm | 重力 cos 分量 |
| ff_B | +0.0078052299 | Nm | 重力 sin 分量 |
| ff_C | -0.0995961725 | Nm | 重力常数分量 |
| ff_Fc | +0.2914237228 | Nm | 库仑摩擦 |
| ff_b | +1.5827220590 | Nm·s/rad | 粘滞阻尼 |

前馈模型：

```
tau_ff(q, v) = ff_A*cos(q) + ff_B*sin(q) + ff_C + ff_Fc*sign(v) + ff_b*v
（|v| < ff_velocity_deadband(0.005 rad/s) 时 sign(v) 取 0）
```

## 拟合质量

| 指标 | 值 |
|---|---|
| rms_G | 0.02879286272434783 Nm |
| rms_F | 0.042142368428077066 Nm |
| 分箱 / 平台 | 18 / 4 |
| 样点 / 时长 | 14929 / 74.640081354 s |
| PD 律校验残差 | 0.42019892653811347 Nm（应接近 0） |

## 怎么填进源码

打开 `tests/y_joint_mit_test_Y2.cpp`，把第 **121~125** 行整段替换为下面 5 行（也可以直接用 UI 上方「源码参数小工具」一键写入）：

```cpp
    constexpr double ff_A  = +0.1151094097742874;  // 重力 cos 分量 (Nm)
    constexpr double ff_B  = +0.007805229856454359;  // 重力 sin 分量 (Nm)
    constexpr double ff_C  = -0.09959617250439226;  // 重力常数分量 (Nm)
    constexpr double ff_Fc = +0.2914237228026842;  // 库仑摩擦 (Nm)
    constexpr double ff_b  = +1.582722058985318;  // 粘滞阻尼 (Nm·s/rad)
```

行号对照：ff_A→L121, ff_B→L122, ff_C→L123, ff_Fc→L124, ff_b→L125

替换后重新编译：

```bash
cmake --build build -j
```

## 注意事项

1. 这 5 个常数是**关节本体的物理量**，与轨迹无关；同一台关节重复测定应在误差范围内一致。
2. 更换关节、重新装配、更换减速箱或编码器零点后必须重测。
3. `ff_velocity_deadband`（默认 0.005 rad/s）需与本表的 `ff_Fc` 配套使用；死区太大在换向点会丢库仑补偿。
4. 前馈不改变速度环特性，速度超调仍需单独调 `kd_joint`。
