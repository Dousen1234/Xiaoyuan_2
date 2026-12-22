# 单关节 MIT 控制封装

单关节控制已经从单电机测试程序中独立出来，当前提供两个控制器：

- `YJointMitController` / `y_joint_mit_control`
  - Y 关节电机：CRA-RI30-40，电机减速比 101；
  - 默认 CAN：`can0`，ID：1；
  - 关节端位置、速度与电机输出端按 1:1 换算。
- `PJointMitController` / `p_joint_mit_control`
  - P 关节电机：CRA-RI50-60，电机减速比 81；
  - 外部锥齿轮副按 1:2 换算，电机输出端角度/关节端角度为 2；
  - 默认 CAN：`can0`，ID：2；
  - 当前仍使用电机自身 MIT 反馈，尚未读取关节端编码器。

两个控制器都通过 `0x71=0` 选择 PT/MIT 八字节模式，以 200 Hz 发送 MIT 指令，并按配置的频率记录电机反馈。轨迹文件中的位置、速度和前馈力矩按**关节端**定义，控制器内部换算到电机输出端：

```text
motor_position = joint_position × motor_output_per_joint
motor_velocity = joint_velocity × motor_output_per_joint
motor_torque   = joint_torque ÷ motor_output_per_joint
```

P 关节的编码器反馈没有混入当前控制闭环。后续编码器通信和安装验证完成后，只需在 P 控制器的反馈源实现中替换位置、速度来源，电机通信和轨迹接口保持不变。

默认启动命令只做 dry-run，不访问硬件：

```bash
./build/y_joint_mit_control
./build/p_joint_mit_control
```

`--execute` 会访问 CAN 并在确认 `RUN` 后解抱闸运动。执行前必须确认现场机械安全、急停可用，并确保轨迹从当前电机位置开始。`--scale` 可用于后续测试阶段缩放位置、速度和前馈力矩，默认值为 1。

本封装不删除原有 `mit_motor_control`、`p_joint_mit_test`、编码器通信测试和轨迹/绘图工具；这些程序继续用于单电机和编码器问题排查。

