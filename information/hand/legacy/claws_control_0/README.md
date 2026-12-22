# claws_control_0：旧硬件无PID版

归档用途：DM-MC02（STM32H723）＋三块100W有Hall三相BLDC驱动器。本目录已撤销本次独立PID改造，后续开发转到 `../claws_control_1`。

## 功能与边界

- 三指绝对/相对角度、单指f1/f2/f3、张开、抓取目标、停止、逻辑设零、清故障和监听。
- 控制为 **speed映射基础PWM＋三指进度差P修正**，不是独立PID；群组由总误差选择共同方向。Hall逻辑角不等于欠驱动手指末端角度。
- 10ms控制周期；运行PWM 200–700‰；启动400ms且不低于250‰。`speed 15`约映射618‰输入，不代表实测15rpm或电流。
- 800ms无有效Hall、500ms通信看门狗、15s运动超时；群组位置差150 counts持续2s触发同步故障。纯0x40允许单指恢复。
- 到位/停止PWM=0、BRAKE释放；无电流、转矩或夹持力闭环。上电无绝对零点，确认张开机械位置后再zero。

## 编译与通信

Keil打开 `firmware_dm_mc02/MDK-ARM/claws_control.uvprojx`，目标 `claws_control`。建议重新Rebuild后烧录到 **DM-MC02**；不要烧录到STM32F103新驱动板。原编译输出保留，本次没有重新构建或烧录。

CAN：1Mbps、经典CAN、11位标准帧、8字节。命令0x180，位置0x181，状态0x182，诊断0x183，故障0x080。运动心跳200ms。完整字段见 [协议](docs/CAN_PROTOCOL.md)。

```powershell
cd E:\霄元\二期\软件\claws_control_0
conda activate xy_software
python -m pip install -r host_demo\requirements.txt
$dll = 'C:\Users\admin\Downloads\创芯科技_CANFD分析仪(Linux版)资料20260818(固件V2.11以上)\二次开发库V1.23\x64\ControlCANFD.dll'
python -m host_demo.claw_demo --interface cxcanfd --channel 0 --dll $dll monitor --duration 3
```

以下指令接在上述 `--dll $dll` 后，运动仅由操作者确认接线、电平和机械余量后执行：

| 指令 | 作用 |
|---|---|
| `move A` / `grip A` | 三指共同绝对Hall逻辑角 |
| `relative D` | 以三指当前平均角度为基准增加D |
| `f1 A` / `f2 A` / `f3 A` | 单指绝对目标，加`--relative`为相对目标 |
| `motor N A` | 指定本地通道1–3 |
| `open` | 目标0°，不是自动寻找机械限位 |
| `stop` / `zero` / `clear` | 正常停止 / 人工确认后设零 / 排障后清故障 |
| `monitor --duration 3` | 只监听 |

运动选项：`--speed 4..17`（旧PWM映射输入）、`--timeout 秒`。绝对目标0–120°；未zero时相对目标允许到-30°，zero后下限0°。

## 测量与验证

历史空抓 `grip31 speed16`，最终[31.31,32.07,31.31]；35mm树脂杆37°曾可靠保持、36°掉落。独立补偿[88.59,86.96,41.43]曾抓牢，[93.36,88.01,41.43]反而不牢；41/42°曾报M3故障，不能作为已验证硬限位。Hall约5.57V问题仍需实物复核。完整记录见 [历史实测](docs/HISTORY.md)，不得迁移成新驱动板参数。

离线测试：在本目录执行 `python -m unittest discover -s tests -v`，12项协议/创芯SDK转换测试。只说明软件编码通过，不代表电机或电气验证通过。
