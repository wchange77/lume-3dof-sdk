# AOC ACA5251 固件工作手册：DFU、原始陀螺输出与 lume-3dof

本目录记录对 **AOC ACA5251**（USB `0483:5743`，测试固件 `1.05.801`，`bcdDevice=2.00`）
的只读固件提取、运行态 HID 协议和原始 IMU 数据。目标是让 `lume-3dof` 拿到未扣零偏的
陀螺读数并在主机侧自己学习零偏，或为后续把核心算法移植进固件提供依据。

## 结果与边界

- **已实现并实测**：通过隐藏但原厂自带的 HID 命令切到 `HID:AGM UnCal`，眼镜输出
  **Report ID 7（46 字节，约 500 Hz）**，内容是未校准的加速度、陀螺仪、磁力计。
- **已实现并实测**：原始 Report 7 经本仓库 C 解码器送进 `lume3dof_update`。5 秒抓包
  2501/2501 帧被接受；**60 秒抓包 30000/30000 帧被接受**，`flags=0x17`（无 `GAP`），
  锁偏后偏航最大偏差约 **0.025°**。5 秒样本学到的零偏约 `[-1.322, -0.415, -0.807] °/s`，
  与固件报告值一致；更长的 60 秒样本学到 `[-1.429, -0.320, -0.802] °/s`（温漂/时段差异）。
- **长跑发现并修正**：Report 7 字节 2..5 的厂商标称计时字段在 60 秒抓包中有约 26% 非标称
  步进并偶尔回退。解码器不再直接拿它积分，改用每帧可靠 +1 的 8 位序号和单调主机接收时钟
  合成平滑时间戳；详见第 3、4 节。
- **已取得**：512 KiB STM32 内部 Flash 镜像（两次只读上传哈希一致），用于静态分析；
  本仓库不分发原厂二进制，复现者按下面步骤从自己的设备读取。
- **尚未完成**：没有生成可刷写的、内含 `lume3dof` 的替换固件，也没有对整片 Flash
  做过写入测试。**SDK 源码不是可以直接刷进眼镜的固件镜像。** 详见“烧到固件里的可行性”。

## 1. 固件备份：STM32 系统 DFU

测试机的进入方式：先把眼镜断开，**同时按住“音量 +”和“音量 −”两个按键，保持按住并将
眼镜插入 USB**。设备会从 `0483:5743` 重枚举为标准 STM32 ROM DFU `0483:df11`、
`iProduct="STM32  BOOTLOADER"`。检查 `lsusb -d 0483:df11` 有结果后再开始读取；
读取完成后拔插一次即可退出 DFU、回到 `0483:5743` 正常运行模式。普通 USB 复位和
1200-baud touch 不会进入这个系统 bootloader。

```sh
# 需要 dfu-util；只读取，不擦除、不写入
sudo apt-get install -y dfu-util
lsusb -d 0483:df11
dfu-util -l

# 测试机枚举：
# alt=3 @Device Feature/0xFFFF0000
# alt=2 @OTP Memory /0x1FFF7000
# alt=1 @Option Bytes /0x1FFF7800
# alt=0 @Internal Flash /0x08000000/0256*0002Kg   (256 * 2 KiB = 512 KiB)

# 只读上传 512 KiB；运行仓库内脚本或手写命令
sudo bash firmware/dfu_readback.sh /tmp/aoc-aca5251-fw.bin
# 等价核心命令：
sudo dfu-util -d 0483:df11 -a 0 -s 0x08000000:0x80000 -U /tmp/aoc-aca5251-fw.bin
sha256sum /tmp/aoc-aca5251-fw.bin
# 202336a2c78912a742330d8b3098f6f0285cb2a36e93667d6a9d675ef25068e6  (1.05.801 测试机)
```

- 镜像：524,288 字节裸 STM32 Flash，链接基址 `0x08000000`，ARM Thumb-2 小端。
- 向量表：初始 SP `0x20005dc0`，复位入口 `0x080001a9`。
- Option Bytes（`0x1FFF7800` 起 16 字节）：`aa f8 ff ff 55 07 00 00 ff ff ff ff 00 00 00 00`。
  首字节 `0xAA` 对应未启用读保护，因此 DFU 能直接上传；不同固件版本可能不同。
- **先保留原镜像和 Option Bytes，再考虑任何写入。** `dfu_readback.sh` 只做 upload。

## 2. 运行态 HID 命令口

两个厂商 HID 接口：

| 接口 | 设备节点示例 | 用途 |
|---|---|---|
| 2 | `/dev/hidraw*` | IMU 数据：默认 Report 2（50 B）；原始模式 Report 7（46 B） |
| 3 | `/dev/hidraw*` | 24 字节中断 IN/OUT 命令口，与 `lume3dof_hid_match_interfaces()` 的绑定一致 |

接口 2 的 64 字节 Report 5 也能承载同一命令；Windows/macOS 的多接口 HID 绑定可直接用
SDK 已匹配出来的命令接口。命令包 24 字节：

```text
00  05          Report ID
01  AA          SOH
02  len         数据长度 0..16
03  01          请求类型（02 表示不返回响应）
04  cmd         命令码
05  seq         序号（每次用新的随机非零字节；重复序号会被忽略）
06  ..data[0..15]
22  00
23  checksum    bytes[0..22] 的字节和 mod 256
```

响应 24 字节：`05 AA len 03 cmd seq data[0..len-1] ... checksum`。

| 命令 | 码 | 参数 | 返回/作用 |
|---|---:|---|---|
| `GET_DATA_OUTPUT_ON_OFF_SW` | `0x11` | 无 | 输出开关，原厂状态 `1` |
| `GET_DATA_OUTPUT_MODE` | `0x12` | 无 | 模式，原厂状态 `0`（NORMAL） |
| `GET_REPORT_DATA_TYPE` | `0x13` | 无 | 原厂状态 `1`（HID:AGM，校准后 Report 2） |
| `SET_REPORT_DATA_TYPE` | `0x17` | 1 字节类型 | `0x14` 切到 HID:AGM UnCal；`0x01` 切回校准 Report 2 |
| `GET_REPORT_RATE` | `0x10` | 无 | 速率状态字节（本次恢复后读回 `1`，实际约 500 Hz） |
| `SET_REPORT_RATE` | `0x14` | 1/2/4/10/100 | 固件日志对应 1000/500/250/100/10 Hz |
| `GET_AGM_SENSOR_BIASES` | `0xF9` | 索引 0/1/2 | 三轴 bias：accel(g)/gyro(°/s)/mag(µT) |
| `GET_FW_VERSION` | `0x02` | 无 | ASCII `1.05.801` |

`0xF9` 数据载荷 15 字节：`index(1) + 三个 signed int32 大端 / 65536 + 尾部 2 字节`。
例：gyro bias 三轴原始整数约 `[-86464, -27040, -52481]` → `[-1.319, -0.418, -0.809] °/s`。

`SET_REPORT_DATA_TYPE` 支持的输出类型字符串还包括 `HID:AGM UnCal and Bias Data` 等调试
格式。测试时选择 `0x10` 曾让设备复位重枚举，因此本仓库只使用稳定的 **`0x14`** 和原厂
**`0x01`**，不复现 `0x10..0x12` 组合报告。

Python 工具（Linux hidraw，仅运行态命令，写权限需要 root）：

```sh
sudo python3 firmware/aoc_aca5251_hid.py status
sudo python3 firmware/aoc_aca5251_hid.py biases
sudo python3 firmware/aoc_aca5251_hid.py raw on     # 切到原始 Report 7
sudo python3 firmware/aoc_aca5251_hid.py raw off    # 恢复 Report 2
sudo python3 firmware/aoc_aca5251_hid.py capture 5 /tmp/raw7.log
sudo python3 firmware/aoc_aca5251_hid.py decode /tmp/raw7.log
```

脚本按 `lume3dof_hid_match_interfaces()` 的同样原则，从 sysfs 自动选择 VID/PID
`0483:5743` 的接口 3 命令口和接口 2 数据口，不依赖固定的 `/dev/hidrawN` 编号。

## 3. Report 7：未校准的九轴原始数据

`SET_REPORT_DATA_TYPE(0x14)` 后，接口 2 改发 Report ID 7，46 字节，实测 5 秒 2501 帧、
60 秒 30000 帧（约 500 Hz）：

| 偏移 | 类型 | 含义 |
|---|---|---|
| 0 | u8 | Report ID `0x07` |
| 1 | u8 | 固件序号计数（每帧 +1，8 位回绕） |
| 2..5 | u32 LE | 固件计时诊断字段（有抖动/回退；**不要直接当单调时间戳积分**，SDK 忽略它） |
| 6..7 | 16 位 LE | 保留原始位型。两份已核实固件的温度编码见下节 |
| 8 | u8 | 头部辅助字节（本次未用于算法） |
| 9..20 | 3 × f32 LE | **原始加速度，g** |
| 21..32 | 3 × f32 LE | **原始陀螺仪，°/s** |
| 33..44 | 3 × f32 LE | **原始磁力计，µT** |
| 45 | u8 | bytes[0..44] 字节和 mod 256 |

原始读数与固件校准量的关系（同一副眼镜静置，5 秒均值；完整样本在 `evidence/`）：

| 量 | 原始 Report 7 | `GET_AGM_SENSOR_BIASES` | 校准后 Report 2 |
|---|---|---|---|
| Accel (g) | `[-0.00522, -0.07314, -1.00763]` | `[+0.08765, -0.08643, +0.00513]` | `[-0.09284, +0.01331, -1.01278]` |
| Gyro (°/s) | `[-1.32178, -0.41483, -0.80646]` | `[-1.31906, -0.41769, -0.80879]` | `[-0.00116, +0.00041, -0.00027]` |
| Mag (µT) | `[-236.485, +43.140, -11.220]` | `[-194.231, +70.077, -123.615]` | `[-42.168, -26.931, +112.447]` |

三轴均满足 **校准后 ≈ 原始 − 固件报告的 bias**。因此原始陀螺在静置时仍有约
`[-1.32, -0.41, -0.81] °/s` 的偏置，必须交给 `lume3dof` 自己估计，不能直接当零偏已扣。

### 温度字段的适用范围

对设备持有人提供的三个版本分别进行了两次只读备份。逐机两份内容一致，镜像内型号与版本和运行时设备信息吻合。这里仅记录协议结论，保留固件和单机数据在本地。

| 固件 | 可核实的字段关系 | 接入建议 |
|---|---|---|
| AOC Glasses 1.05.801、LUMIGlasses 1.05.731 | 固件诊断把同一 Q16 量标为摄氏温度。打包时转换为浮点，乘 100 并截断，写入两份报文缓冲区的偏移 6 和 7。Report 7 发送其中一份，F9 尾部从另一份按低字节在前复制。 | SDK 保留 `onboard_count` 的原始位型。正温样本可按每计数 0.01 °C 理解固件标度。未校准绝对温度，未验证负温与溢出的含义。 |
| PGlass2P 1.06.514 | F9 也从共享缓冲区复制两字节。尚未确认上面两款的温度换算或浮点 Report 7 布局在此版本成立。 | 保持独立协议判断。没有验证字段时将温度视为未知。 |

F9 请求的 0、1、2 选择不同种类的偏置。尾部字段共用一个来源，顺序读取期间数值可以更新，不能用它们构造三个独立温度通道。温度标度的证据不验证任一零偏模型，也不给出航向精度上界。观察到暖机与慢滑同时发生，仍需在独立温区和有角度参照的条件下检验因果关系。

## 4. 在主机侧接入 lume-3dof（已实测）

新增的 SDK API（`include/lume3dof_hid.h`）：

```c
uint8_t cmd[24];
lume3dof_hid_build_enable_uncal(seq, cmd);          // SET_REPORT_DATA_TYPE(0x14)
// 把 cmd 写到命令口的 OUT 端点，例如接口 3 的 24 字节中断 OUT
// 读回 24 字节响应；检查报文头、Report ID、命令码和校验和：
int ok = lume3dof_hid_matches_report_type_ack(resp, 24, 0x14, seq);

lume3dof_hid_decoder dec;
lume3dof_hid_decoder_init(&dec);                    // 切换报告类型后必须重新初始化
lume3dof_hid_sample hs;
if (lume3dof_hid_decode_agm_uncal(&dec, packet, 46, recv_ns, &hs)) {
    lume3dof_pose pose;
    lume3dof_update(filter, &hs.sample, &pose);
    // hs.sample.gyro 已是 rad/s（原始 °/s 仅做单位转换）
    // hs.sample.accel 已是 m/s²（原始 g 仅做单位转换）
}
```

- `lume3dof_hid_build_set_report_type(seq, type, out)` 只接受有效非零序号和 0x01 或 0x14；
  `lume3dof_hid_build_enable_agm()` 仍发送原厂校准类型 `0x01`。
- `lume3dof_hid_decode_agm_uncal()` 校验 Report 7 字节和。60 秒实测显示字节 2..5 的厂商
  计时字段有约 26% 非标称步进且偶尔回退，直接积分会误判成 4 ms 帧或负间隔并触发
  `LUME3DOF_GAP`。解码器把该字段仅存入 `raw_timestamp` 作诊断，时间改用字节 1 的可靠
  8 位帧序号推进合成单调时钟；单调主机接收时间 `recv_ns` 只用于 1 秒窗口的慢速采样周期
  标定与真正停流的检测。`lume3dof_hid_sample_rate_hz()` 可读当前估计（长跑约 500.04 Hz）。
- 退出或崩溃恢复时调用 `SET_REPORT_DATA_TYPE(0x01)`，或复位眼镜回到默认校准输出。

本仓库自带真实 5 秒原始抓包 [agm-uncal-report7-5s.log](evidence/agm-uncal-report7-5s.log)
（2501 帧）、60 秒原始抓包 [agm-uncal-report7-60s.log](evidence/agm-uncal-report7-60s.log)
（30000 帧）和对照的校准 Report 2 抓包
[agm-calibrated-report2-5s.log](evidence/agm-calibrated-report2-5s.log)。回放验证：

```sh
cmake -S . -B build && cmake --build build --parallel
./build/lume3dof_replay_agm_uncal firmware/evidence/agm-uncal-report7-5s.log
./build/lume3dof_replay_agm_uncal firmware/evidence/agm-uncal-report7-60s.log
```

实测输出：

```text
5 秒抓包：
frames=2501 decoded=2501 accepted=2501 flags=0x17 bias_ready=1
bias_deg_s=-1.3224 -0.4151 -0.8066
sample_rate_hz=500.04
after_lock_yaw_final_deg=0.01659 max_abs_deg=0.01676

60 秒抓包（静置，锁偏后约 58.5 秒观测）：
frames=30000 decoded=30000 accepted=30000 flags=0x17 bias_ready=1
bias_deg_s=-1.4288 -0.3202 -0.8017
sample_rate_hz=500.04
after_lock_yaw_final_deg=-0.01925 max_abs_deg=0.02471
```

`flags=0x17` = `VALID | GRAVITY | BIAS | REST`。也就是说，不刷固件、只切到原厂已有原始
Report 7，LUME 算法就能在真实原始数据上建立自己的零偏估计，避开固件动态补偿可能造成的
“扣两遍”。

## 5. 烧到固件里面的可行性（当前结论：算法可移植，整机补丁尚未完成）

### 已量出的硬指标

- 用 ARM GNU 工具链 10-2021.10、`-std=c99 -Os -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16
  -mfloat-abi=hard -ffunction-sections -fdata-sections` 交叉编译通过（Cortex-M33 同尺寸）：

| 目标文件 | `.text` | `.data` | `.bss` |
|---|---:|---:|---:|
| `lume3dof.c` 核心 | **7,792 B** | 0 | 0 |
| `lume3dof_hid.c`（含原始 Report 7 与抗抖动时间支持） | 6,566 B | 0 | 0 |
| `lume3dof_wear.c` | 3,154 B | 0 | 0 |
| 合计（未链接） | **17,512 B** | 0 | 0 |

  512 KiB Flash 在容量上足够；但这些只是目标文件，未算链接进来的 libm/libgcc 辅助函数。
- 核心目前依赖 `malloc/free`（`lume3dof_create/destroy`）、`memset`、double 软浮点
  （`__aeabi_d*`）以及 libm 的 `sqrt/sin/cos/atan2/expm1`。整库的 HID/wear 还依赖
  `floor/fmin/fmax/acos/fmod`。测试机固件有单精度硬件浮点指令，但 SDK 用 double，
  Cortex-M4F 的 double 需要链接软浮点运行库；不是“复制 .o 就能跑”。
- 原厂固件镜像里已有完整的 STM32 启动、USB/音频/HID 枚举、ICM42688+AK09918 驱动、
  AGM/eMPL 闭源融合块、显示桥管理。它是一个 512 KiB 链接后的应用镜像，不含供第三方
  重链接的链接脚本、库文件和构建配方。虽然镜像尾部能看到擦除区，但不能仅凭镜像把它
  当作可安全注入的代码洞。

### 三条落地路径

1. **主机侧先落地（推荐，已验证）**：眼镜发原始 Report 7 → USB HID 传到
   LUMI/PC/盒子的 `lume3dof`。当前 SDK 已支持，零 Flash 修改，随时可回退。需要解决的是
   主机端 500 Hz 调度与时间戳，不需要替换片上 AGM。
2. **原厂源码级移植（真正片上运行的最短可靠路线）**：拿到主控固件源码/链接脚本后，把
   `lume3dof.c` 作为 C99 模块链接进应用，替换或旁路 AGM 的 3DoF 姿态输出回调，保留
   原厂 ICM42688 驱动、磁力计、电源管理、HID 协议，然后把 LUME 四元数/欧拉角按既有
   报告格式上报。需要提供静态分配入口、移植浮点数学库，并在真机确认传感器坐标系、
   陀螺符号和满量程一致。做完这些之后才谈得上烧写新镜像。
3. **纯二进制补丁**：从现有 512 KiB 镜像做二进制级 Hook 也在理论上可做，但必须先精确
   找出厂商 AGM 输出被消费的调用点、RTOS/中断上下文、栈和时序余量，再把 `lume3dof`
   与数学库放进安全区域并重定位。这需要动态调试与大量真机验证；本仓库**没有**产出
   这种固件，也不把未经验证的 bin 当作可刷包。

### 如果继续做片上移植

优先级从高到低：

1. 去掉 `malloc/free`：提供静态 `lume3dof` 存储和 `lume3dof_init(lume3dof *, ...)`
   入口，保留现有 ABI 作为宿主层薄包装；这对 MCU 最实际。
2. 先测 Cortex-M4F 上完整核心加 libm 的真实链接大小与单次 `lume3dof_update` 周期数；
   当前只有目标文件尺寸与主机性能，**没有 M4F 实测算力数据**。每帧仅 500 Hz（2 ms
   预算），但 double 软浮点开销需以实机为准。
3. 确认上游固件的 ICM42688 原始数据路径和坐标系，复用 `lume3dof_update`；用静止摆放
   与已知转动核对轴向/符号。原始 Report 7 的九轴字段顺序和单位已由本仓库验证，可作
   对照基准。
4. 设计失效回退：保留原厂槽、双分区或 DFU 可恢复路径，更新前确认设备是自有且能进入
   STM32 ROM DFU；验证失败能恢复原镜像与 Option Bytes。
5. 真机验收：上电静止 30 s 内 `BIAS` 置位、零偏与原始陀螺均值相符、转头返回误差、
   拔插/复位恢复；与主机 Report 7 路径同一份运动数据对比姿态。

## 6. 优化建议

- **避免双重零偏扣除**：若主机算法在 `lume3dof` 内还有零偏估计，就让眼镜发原始
  Report 7；不要拿已校准的 Report 2 再训练同一套 bias。需要校准后的方便数据时才发
  `0x01` 切回。
- **先校准传感器比例再调算法**：校准后的 Report 2 曾测得加速度模长偏高（另一轮诊断约
  1.0466 g，超过 `lume3dof` 静态重力门限 0.45 m/s²），原始 Report 7 的均值约
  1.01 g。真机上应优先核对比例/轴向，别用软件门限硬吃传感器标定错误。
- **利用静止停顿**：`lume3dof` 只在低通角速度变化 ≤0.05°/s、重力模长合格时学零偏；
  佩戴时轻微头部晃动不应被当成静止。首次学习约 1.5 s，若已有错误 bias 则需 30 s
  真静止才替换；这是设计行为。
- **时间戳**：Report 7 用 SDK 解码器合成的单调时间（序号 × 慢速标定周期）；不要直接把
  字节 2..5 当硬件时间戳，也不要用墙上时钟。传给解码器的 `recv_ns` 应来自单调时钟；
  切换报告类型或拔插后重新 `lume3dof_hid_decoder_init()`，并调用
  `lume3dof_restart()` 保留已学 bias、重置姿态。
- **控制通道**：每次命令换新 SEQ 并校验 8 位和；`hidraw` 一次 read 可能合并多个输入
  报告，按 Report ID 定长拆帧。批量测试时避开 `0x10..0x12` 复合输出模式。

## 7. 证据文件

- `evidence/agm-uncal-report7-5s.log`：2501 帧真实原始 Report 7（5 秒静置）。
- `evidence/agm-uncal-report7-60s.log`：30000 帧真实原始 Report 7（60 秒静置，
  用于长跑时序与锁偏后偏航稳定性回归）。
- `evidence/agm-calibrated-report2-5s.log`：2499 帧同一副眼镜校准 Report 2 对照。
- `evidence/hid_report_descriptors.txt`：两个 HID 报告描述符原始十六进制。
- `aoc_aca5251_hid.py`：运行时命令/原始采集/解码参考实现。
- `dfu_readback.sh`：DFU 只读提取 512 KiB 内部 Flash。

固件哈希与镜像本体不放在本仓库：镜像由你自己的设备读取并核对 SHA-256；不要把替换
固件刷到非自有设备。
