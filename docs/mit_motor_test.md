# MIT 单电机测试

本测试使用 CRA 3040/5060 的八字节 MIT/PT 协议工具。先构建工具：

控制模式的字段语义如下：

- `position`：使用常值或轨迹期望位置，发送 Kp/Kd，期望速度强制为 0；
- `velocity`：使用常值或轨迹期望速度，发送 Kd，位置和 Kp 强制为 0；
- `current`：把期望电流换算成前馈力矩；
- `torque`：直接发送前馈力矩；
- `mit`：跟踪 PT 形式的轨迹，同时发送期望位置、期望速度、Kp/Kd 和前馈力矩。

以上模式最终都通过同一帧 8 字节 MIT 指令发送；`mit` 模式不是另一次独立的 PT
模式切换。五次多项式等轨迹由轨迹生成程序提供，`mit` 模式使用其中的位置和速度列。

```bash
cmake -S . -B build
cmake --build build --target generate_mit_trajectory mit_motor_control -j
```

## 生成轨迹

数据统一存放于 `Data_logger/`（`trajectories/` 放轨迹、`measurements/` 放测量日志、
`simulation/` 放仿真日志），目录由程序自动创建。**文件名固定、每次运行直接覆盖上一份**，
不再按日期分目录、不再自动编号，也没有 `--date` / `--prefix` / `--output-dir` 之类的参数：

```bash
build/generate_mit_trajectory \
  --model 3040 --kind quintic --duration 5 --hz 200 \
  --start 0 --target 0.5 --kp 5 --kd 1 --torque 0
# 固定写到 Data_logger/trajectories/trajectory.csv（覆盖上一份）
```

也可以使用 `--kind sine --offset ... --amplitude ... --frequency ...` 生成正弦轨迹，或用 `--points RAD,...` 指定多段五次轨迹。

## 控制与记录

控制程序默认以 **200 Hz** 发送目标帧、以 **100 Hz** 写入日志。先不加 `--execute` 做 dry-run 检查首帧；确认接线、供电和 CAN 接口后再执行实机测试：

单电机 `mit_motor_control` 按原始轨迹和控制参数发送指令，不再使用安全系数缩放或额外的电流、力矩、速度阈值。需要安全缩放和限值保护时，使用单关节 P 关节测试程序；两者的保护策略相互独立。

```bash
build/mit_motor_control --can can0 --id 1 --model 3040 \
  --mode mit --kp 5 --kd 0 --torque 0 --execute --enable \
  --pt-mode-value 0 --brake-on-exit
```

轨迹固定读 `Data_logger/trajectories/trajectory.csv`，日志固定写到
`Data_logger/measurements/mit_log.csv`（`--simulate` 时写到 `Data_logger/simulation/sim_log.csv`），
每次运行覆盖，同目录下同时刷新 `<日志名>.trajectory.csv` 和 `<日志名>.meta.txt`。

实机执行必须明确指定 `--enable`，程序会读取当前位置，写入并校验 **0x71=0 的 PT/MIT 模式**，再以使能前位置保持帧解抱闸，避免跳到轨迹首点。按照当前 CAN 协议表，`0x71=0` 是人型接口力位混合（PT/MIT）模式，`0x71=1` 是八字节轮廓位置模式；程序固定使用 `0`，读回不一致就拒绝运动。

由于日志文件名固定、每次运行覆盖，对比多组 Kp/Kd/前馈扭矩时需要手动把上一组日志留存
（例如改名或复制到别处），再跑下一组：

```bash
build/mit_motor_control ... --mode mit --kp 5 --kd 0 --torque 0 --execute --enable --pt-mode-value 0
cp Data_logger/measurements/mit_log.csv /tmp/mit_kp.csv
build/mit_motor_control ... --mode mit --kp 0 --kd 1 --torque 0 --execute --enable --pt-mode-value 0
cp Data_logger/measurements/mit_log.csv /tmp/mit_kd.csv
build/mit_motor_control ... --mode mit --kp 0 --kd 0 --torque 0.1 --execute --enable --pt-mode-value 0
cp Data_logger/measurements/mit_log.csv /tmp/mit_torque.csv
```

## 曲线对比

将期望轨迹与三组日志叠加，生成位置、速度、扭矩和电流四类 PNG（原 `compare_mit_data`
已并入绘图脚本，功能等价）：

```bash
python3 Draw/plot_motor_log.py --kind mit \
  /tmp/mit_kp.csv /tmp/mit_kd.csv /tmp/mit_torque.csv \
  --trajectory Data_logger/trajectories/trajectory.csv \
  --labels kp,kd,torque -o Draw/pic
```

输出文件为 `Draw/pic/mit_position.png`、`mit_velocity.png`、`mit_torque.png`、`mit_current.png`。
不带任何输入文件时直接读固定路径 `Data_logger/measurements/mit_log.csv` 与
`Data_logger/simulation/sim_log.csv`，并自动叠加 `Data_logger/trajectories/trajectory.csv`。

## 查询电机当前限制参数

`taihu_motor_query` 只读协议参数，不修改电机。它会查询当前电流、速度、位置、错误状态，
最大/最小电流、最大/最小速度、加速度、软件位置限位、位置环增益，以及协议表中
PT 解析的减速比、Kp、Kd、Kt、扭矩和电流量程。输出优先保留协议原生值：电流 mA、速度
0.01Hz、位置 cnt、Int32/float 参数原值，并附带原始 CAN 返回帧：

```bash
build/taihu_motor_query --can can0 --id 2 --model 5060 --execute
```

其中 `0x35/0x36/0x37` 是普通位置/速度/电流模式的电流限制，`0x18/0x19` 是速度限制，
`0x41~0x49` 的六字节读命令是 MIT/PT 解析参数。每项同时打印原始 CAN 返回帧，便于核对协议。

## 可复现实验工具链（C++）

实验参数集中在每个 `.cpp` 顶部的 `settings` 命名空间。修改后重新编译即可。默认只
读取 `Data_logger/trajectories/trajectory.csv`，日志固定名覆盖上一份，不覆盖其它实验文件。

```bash
cmake --build build -j4 --target generate_mit_trajectory mit_motor_control taihu_motor_query
build/generate_mit_trajectory
build/mit_motor_control --simulate
python3 Draw/plot_motor_log.py --kind mit
```

轨迹保存为 `Data_logger/trajectories/trajectory.csv`，测量保存为
`Data_logger/measurements/mit_log.csv`（仿真为 `Data_logger/simulation/sim_log.csv`），
每个日志文件同时刷新 `.trajectory.csv`（轨迹快照）和 `.meta.txt`（元数据）。
绘图脚本默认读这两个固定日志并输出到 `Draw/pic/`。

控制程序内部有轨迹读入、控制和日志写入的独立工作单元，控制频率默认 200Hz，日志默认
100Hz。真实运行需要显式 `--execute`，并在终端输入 `RUN`；否则只做 dry-run 或
`--simulate` 软件验证。现场当前 PT/MIT 模式要求 `0x71=0`，程序会写入并读回校验；读回 1（八字节轮廓位置模式）时拒绝发送 MIT 控制。

状态读取工具支持交互输入只读帧，例如 `04`、`003#04` 或 `42 40 00 00 00 00`；
它拒绝运动、写参数、清错、停止和 OTA 帧，避免把查询工具当成控制工具。

## 当前 5060 位置跟踪实验记录

当前测试任务为：在 **1.5 s** 内完成输出端位置轨迹

```text
0° → 180° → 0°
```

已观察到电机实际位置和速度对期望轨迹存在一定跟踪偏差，暂时不能完全跟随期望曲线。
当前已知测试条件和待验证因素如下：

- 母线电压存在供电上限，电压变化可能影响可用电流和峰值输出能力；
- 电机内部速度限制当前设置为 `±9500 (0.01Hz)`，仍可能限制快速运动性能；
- 当前使用五次多项式轨迹，轨迹尚未替换为梯形速度、S 曲线或其他限加速度轨迹；
- 偏差的具体主导原因尚未确定，需要结合母线电压、电流、速度、扭矩和误差曲线进一步区分。

因此，现阶段结论是“1.5 s 的 0°→180°→0°任务存在跟踪不足”，不能仅凭现有数据确定是电压、厂家软限位或五次多项式轨迹中的单一因素造成。后续应保持其他条件不变，分别比较轨迹类型、母线电压和速度限制。
