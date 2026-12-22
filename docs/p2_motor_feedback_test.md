# Ptests-1123：P2「纯电机端反馈」闭环测试

与 `tests/p_joint_mit_test_P2.cpp` 的唯一实质差别是**反馈来源**：

| 量 | 原程序 P2 | 本程序 |
|---|---|---|
| 位置反馈 `q` | 关节端 MPT 编码器 | 电机 MIT 反馈帧 `position_rad` ÷ 2（乘符号） |
| 速度反馈 `dq` | 编码器位置差分 | 电机 MIT 反馈帧 `speed_rad_s` ÷ 2（乘符号） |
| 力矩反馈 `tau` | — | 电机 MIT 反馈帧 `torque_nm` × 2（乘符号） |

折算公式（与下发力矩互为逆运算）：

```
theta_joint  = joint_to_motor_sign * motor.position_rad  / motor_output_per_joint   // ÷2
dtheta_joint = joint_to_motor_sign * motor.speed_rad_s  / motor_output_per_joint   // ÷2
tau_joint    = joint_to_motor_sign * motor.torque_nm    * motor_output_per_joint   // ×2
```

力矩是 **×2**（减速器降速增矩，由虚功原理 `tau_motor*dphi = tau_joint*dtheta` 且 `dphi = 2*dtheta` 推出）。

## 编码器可完全关闭

编码器默认全程读取，但只用于**对照与告警**，任何异常都不会中止运动。要把编码器彻底摘掉
（例如把它接到另一台设备的上位机单独监测），有两条途径：

```bash
./build/p2_motor_feedback_test --execute --no-encoder
```

或把源文件顶部 `settings::enable_encoder` 置 `false` 后重编译。

`--no-encoder` 时：

- 不打开 `/dev/ttyUSB0`、不标零、不启动采集线程（编码器被拔走也不会报错退出）
- 日志仍为 **21 列**，索引 `3 / 4 / 13 / 18 / 20`（`encoder_joint_pos_rad`、
  `encoder_joint_vel_rad_s`、`encoder_status`、`fold_vs_encoder_deg`、`encoder_age_ms`）
  写 `nan`，其余列定义不变，绘图脚本无需改列索引
- 进度行不显示 `q_enc`，结尾不打印「编码器−电机折算 最大偏差」

与 `--zero-only` 互斥（后者本身就是编码器标零操作），同时给出会直接退出码 2。

## 运行

```bash
cmake --build build --target p2_motor_feedback_test
./build/p2_motor_feedback_test                    # dry-run，只校验轨迹
./build/p2_motor_feedback_test --execute          # 实机（编码器仍在，仅作对照）
./build/p2_motor_feedback_test --execute --no-encoder
python3 Draw/plot_p2_motor_feedback.py            # 出图，自动跳过编码器相关曲线
```

## ⚠ 日志是同名覆盖

输出固定写到 `Data_logger/measurements/p2_motor_feedback_log.csv`（`nextLogPath()` 用固定文件名）。
跑新实验前请先备份上一次的日志，否则会被覆盖。

## 其他参数

| 参数 | 作用 |
|---|---|
| `--can <iface>` | CAN 接口名，默认 `can0` |
| `--id <1-127>` | 电机 CAN ID，默认 `3` |
| `--no-zero` | 跳过编码器标零，沿用已有零点（不写 Flash） |
| `--no-encoder` | 完全不访问编码器 |
| `--zero-only` | 只做编码器标零与读回，不解抱闸运动 |
| `--skip-unlock` | 跳过 `0x1C` 电流=0 解抱闸，只用 MIT 力矩帧（A/B 对照用） |