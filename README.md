# lume-3dof-sdk

独立 C99 六轴 3DoF 姿态解算库（ABI 1，MIT 协议），面向 AR 眼镜与头戴显示设备。只依赖 C 标准库和 `libm`，不绑定渲染器、播放器或系统 USB 驱动。

公开接口分成四部分，按需选用。

- `include/lume3dof.h`：惯性系重力低通 + 静止零偏估计的 3DoF 姿态融合、偏航回正与全姿态安装倾角回正、ENU/RUB 坐标换算。
- `include/lume3dof_hid.h`：按 USB HID 描述符特征匹配通用 6-DoF AGM 报告（不写死厂商 VID/PID）、端序判断与强制校验和、非 1 MHz 硬件时钟动态标定、计数补齐与单调时间戳仲裁；另支持 ACA5251 的原始九轴 Report 7（`HID:AGM UnCal`）命令与解码。
- `include/lume3dof_wear.h`：桌面静置/佩戴检测、一次性的摘戴宽限重对齐，以及视线长时间偏离工作区后的空视回正。

- `include/lume3dof_tracker.h` 供实时接入。一个实例对应一副眼镜的一条数据流，负责帧验证、静置候选、显示保持、佩戴事件和中断恢复。

## 0.4.0 接入说明

新增可选的匀速偏航显示修正。默认关闭。已配对且完成可信静置标定的 Report 7 可以调用 `lume3dof_tracker_set_yaw_guard(t, 1)`。调用方还须启用显示保持。连续约 6 秒的运动证据满足条件后，仅修正新产生的显示偏航增量和预测速度。真实的匀速慢转仍可能被误判。高精度测量使用未做显示修正的四元数。详见 [接入条件及边界](docs/tracker.md#匀速慢滑修正)。

直接编译源码时请连同 `src/lume3dof_yaw_guard.h` 一起保留。它由跟踪器内部引入，安装后的应用只需四个公开头文件。

若希望静看时画面少受微动影响，并在越过屏幕边缘后直接转回，可另行编译[可选视窗模块](extras/viewport/README.md)。它在渲染线程消费显示航向，只调整水平像素位置。极慢动作可能被抑制。需要固定空间坐标的场景应使用独立映射。固件温度字段和适用版本见[报文说明](firmware/README.md#温度字段的适用范围)。

- 兼容 ABI 1，保留原有函数和状态大小。新增学习开关、临时/已确认零偏读写、佩戴阶段和布局查询。软件与动态库须成套更新。
- 两个解码器各用独立实例。Report 7 接受 46 字节，Report 2 接受 50 字节，通用解码器只接受零填充。Windows 的单次 HID 读取可能带有非零尾部，在已核对描述符长度和模式的情况下先用 `lume3dof_hid_windows_payload_length` 校验并截取有效载荷。无校验协议需单独适配。九个浮点数必须有限。Report 2 以 500 Hz 为启动假设，取到三个接近重力的同向单位判断后才报告单位就绪。实时程序请检查 `lume3dof_hid_units_ready`。其他采样率的设备需要额外标定。
- 固件四元数 Report 3 使用独立函数 lume3dof_hid_decode_quaternion。26 字节大端 Q30，验证末字节校验和、单位模长和传输填充。仅标明当前姿态有效，不提供主机估偏、温补或绝对航向。主机须检查内容长期不变和接收超时。
- 时钟以纳秒计，严格大于 50 ms 视为间断。间断帧不积分。处理 `GAP` 后重新开始姿态和佩戴检测，切换设备或报文类型要清除旧状态。相同传感器、相同单位、相同基准下才能沿用标定。
- 默认保留低层自动学习行为供离线静置录制和兼容旧接入。实时应用应在创建和 reset 后调用 `lume3dof_set_learning(f, 0)`，保持当前积分零偏不变。用户确认放稳后，用第二个独立实例估计候选，检查连续有效的 `VALID | BIAS | REST` 及变化范围，之后再用 `lume3dof_set_bias(f, b, 1)` 提交。中断、超时和拒绝时丢弃候选。恒速绕重力轴转动仅凭六轴信息无法与静止零偏区分。
- 该库不访问 USB、不唤醒设备、不持久化序列号或加载任何眼镜的热模型。命令应核对物理接口、请求序号、回复校验和及状态回读。使用 `lume3dof_hid_matches_report_type_ack` 匹配请求，退出时恢复本会话改变的原状态。低层报文构造函数对非法类型或零序号返回全零缓冲区，调用方不得发送。

## 实时跟踪

按实际协议选择数据流。明确知道设备的 Report 2 未经固件扣偏时才使用 `LUME3DOF_TRACK_UNCORRECTED2`。应用负责核验接口、序列号、固件与数据新鲜度。详见 [实时接入说明](docs/tracker.md)。

低层姿态始终可与显示角度分开观察。可选静止保持会降低极慢动作灵敏度。显式开启临时修正后，只在用户确认放稳且候选通过的连续静置期跟踪变化，移动后冻结，重启后清除。保持画面静止不能证明传感器没有漂移。六轴传感器没有绝对航向参考，请在必要时提供人工回正或外部参考。

## 实机问题修正

在 AR 眼镜实机调试中暴露出三类问题，这一版已修进库里并补齐回归测试：

1. 陀螺仪出厂零偏与防误学漂移：首次锁偏前允许最高 3.0°/s 出厂零偏，但要求低通角速度相对静止起点漂移不超过 0.05°/s 才成为静止候选，并以整段均值作为零偏估计（避免戴在头上时的微弱慢晃被误学成零偏）；已有零偏只在一致时微调，若连续符合条件满 30 s 仍对不上则自动替换而非永久锁死。同时新增 `lume3dof_restart`（重新戴上/拔插时重置姿态但保留已学到的零偏，ABI 保持 1）。
2. 眉梁 PCB 常带 15°–45° 物理装配俯仰角：新增 `lume3dof_recenter_full`，直接记录传感器到头部的刚体变换，任意装配倾角下纯水平转头不串出侧倾；佩戴检测的直立判据改为可配锥角（默认 60°），45° 装配角不再误判为未佩戴。
3. USB HID 实时流易被异常字段或时钟偏差卡死：解码器不再因磁力计超限丢弃六轴帧（桌面金属附近不影响 6-DoF），按主机单调时钟动态标定非 1 MHz 硬件计数器（例如 900 kHz MCU 时钟），时间戳偶发重复时借 16 位包序号平滑补齐；仲裁器在批量取包时保留超过 1 ms 的队列延迟，避免把积压包压成微秒级 `dt`。

## ACA5251 原始陀螺输出与固件资料

针对 AOC ACA5251（USB `0483:5743`，固件 `1.05.801`）的实测见
[firmware/README.md](firmware/README.md)：断开眼镜，同时按住**音量 + 和音量 −**再插入
USB，可进入 STM32 ROM DFU（`0483:df11`）只读提取 512 KiB Flash；原厂固件自带隐藏 HID
命令 `SET_REPORT_DATA_TYPE`，设为 `0x14`（`HID:AGM UnCal`）后输出未扣零偏的
**Report 7（46 字节，约 500 Hz）**。

本库新增 `lume3dof_hid_build_enable_uncal()`、`lume3dof_hid_is_enable_uncal_ack()` 和
`lume3dof_hid_decode_agm_uncal()`。真实 **60 秒静置抓包**回放（`lume3dof_replay_agm_uncal`）：
**30000/30000 帧全部被接受**，`flags=0x17`（`VALID | GRAVITY | BIAS | REST`，无 `GAP`），
SDK 自己学到陀螺零偏约 `[-1.429, -0.320, -0.802] °/s`，锁偏后约 58.5 秒内偏航最大偏差
**0.0247°**、终值 `-0.0193°`。5 秒抓包 2501/2501 帧同样通过（零偏约
`[-1.322, -0.415, -0.807] °/s`，最大偏航偏差 `0.0168°`）。这样主机侧就能让 LUME
自己估计零偏，不再在已校准的 Report 2 上重复扣除。

长跑还发现 Report 7 字节 2..5 的厂商计时字段会抖动和回退：SDK 解码器不拿它积分，只作
诊断字段保留；时间由可靠递增的 8 位帧序号与单调接收时钟合成，停流超过 50 ms 仍会正确
置 `LUME3DOF_GAP`。细节见 [firmware/README.md](firmware/README.md)。

`lume3dof` 核心已用 ARM GCC 交叉编译到 Cortex-M4F（`-Os` 目标文件约 7.8 KiB，全库三层
约 17.1 KiB），但完整可刷固件尚需厂商源码/链接脚本与片上移植；SDK 本身不是可直接烧写的
镜像。可行性、限制与移植清单见 [firmware/README.md](firmware/README.md)。

### 用 LUME 长期稳住 3DoF 的推荐配置

漂移治理优先用**主机侧原始 Report 7 + `lume3dof` 自己学零偏**，不改 Flash：

1. 打开眼镜后发送 `SET_REPORT_DATA_TYPE(0x14)` 并核对 ACK；重新 `lume3dof_hid_decoder_init`，
   只把 `lume3dof_hid_decode_agm_uncal()` 输出的样本送进 `lume3dof_update()`。
2. 上电后先让眼镜静止约 1.5 s，等待 `LUME3DOF_BIAS | LUME3DOF_REST`；之后再做转头操作。
   学习前需独立确认设备已放稳，戴上前关闭学习。
3. 摘戴或 USB 短暂中断用 `lume3dof_restart()` 保留已学零偏、重置姿态；恢复数据后调用
   `lume3dof_recenter_full()` 把当前朝向设为正前方。眼镜断电重启或更换设备则用
   `lume3dof_reset()` 重新学习。
4. 主机需要监视流格式：眼镜复位后可能回到原厂校准的 Report 2。发现 Report 2/3 或静默时
   先确认物理设备与原状态，再按需请求原始流并重新初始化解码器；若只是 USB 短断且仍收到 Report 7，用 `restart`。
   不要在同一 `lume3dof` 实例里混喂原始和已校准 gyro。
5. 每帧检查返回值与 flags：超过 50 ms 的输入断档会置 `LUME3DOF_GAP` 并停止盲目积分；
   恢复后按上述流程回正。视线长时间偏离可结合 `lume3dof_wear` 的空视回正或保留用户手动
   回正键（`lume3dof_recenter_full`）。
6. 静止至少 30 s 后仍没有 `LUME3DOF_BIAS`，先检查原始加速度模长、时间戳单调性和 HID
   校验，不要直接放宽容差硬吃标定错误。

**物理边界**：六轴 IMU 没有绝对航向基准，长时间持续转动时零偏与真实转动在数学上不可完全
区分，因此“永远零漂、无需任何外部参考”不是六轴算法能保证的承诺。这里能做到的是：原始数据
不被固件二次扣偏、静止零偏被正确学习并保留、断流不盲积分、摘戴/复位后可恢复；若要长期绝对
航向，需要磁力计/视觉/外部参考或定期手动回正。`lume3dof` 的静止训练、30 s 错偏纠正、
`restart`、摘戴检测和 `recenter_full` 就是为长期佩戴准备的保护措施。

## 坐标系与接口

- 核心输入：`lume3dof_sample` 接收单调纳秒时间戳、机体系角速度（rad/s）和比力（m/s²）。静止正放时比力朝 `+Z`（右手系 ENU：`+X` 右、`+Y` 前、`+Z` 上）。
- 核心输出：`lume3dof_pose` 返回机体到 Z 向上参考系的单位四元数 `wxyz[4]` 和状态位：
  - `LUME3DOF_VALID`：已用重力初始化倾斜（不代表有绝对指南针航向）。
  - `LUME3DOF_GRAVITY`：本帧执行了重力修正。
  - `LUME3DOF_BIAS`：已自动建立静止陀螺仪零偏估计。
  - `LUME3DOF_GAP`：输入中断超过 50 ms，跳过盲目积分，直到回正或重置后清除。
  - `LUME3DOF_REST`：当前样本满足静止估计条件。
- 渲染器如果用 Y 向上右手系（RUB：`+X` 右、`+Y` 上、`+Z` 后，常见于 OpenGL / Vulkan / Android），调用 `lume3dof_quat_enu_to_rub` 或 `lume3dof_enu_to_rub_vec3` 转换即可。
- 每个 IMU 流使用独立的 `lume3dof` 实例，同一实例由调用方串行访问。非法数值、重复或倒序时间戳返回错误码，不改内部状态。

```c
#include "lume3dof.h"

lume3dof *f = lume3dof_create();
lume3dof_sample s = {0, {0, 0, 0}, {0, 0, 9.80665}};
lume3dof_pose p;

if (f && lume3dof_update(f, &s, &p) == LUME3DOF_OK && (p.flags & LUME3DOF_VALID)) {
    /* 任意装配倾角或仰卧姿势下把当前朝向设为正前方： */
    lume3dof_recenter_full(f);
    double rub[4];
    lume3dof_quat_enu_to_rub(p.wxyz, rub);
}
lume3dof_destroy(f);
```

完整示例见 `examples/basic_c.c`。

## 构建与验证

```sh
# 主机构建并运行 20 项原生自测与示例（BUILD_DIR 为源码目录外的绝对路径）
bash verify.sh /tmp/lume3dof-build

# 可选：回放真实的 ACA5251 原始 Report 7 抓包，查看 lume3dof 学到的零偏
/tmp/lume3dof-build/lume3dof_replay_agm_uncal firmware/evidence/agm-uncal-report7-5s.log

# 可选：下载固定版本并校验 SHA-256 的 BROAD 光学真值数据，运行 19 段对照实验
# 需要 Python 3 + numpy / scipy / h5py
python3 tests/fetch_broad.py /tmp/broad-data
bash verify.sh /tmp/lume3dof-build /tmp/broad-data

python3 tests/fetch_broad.py --holdout /tmp/broad-holdout
python3 tests/benchmark.py /tmp/lume3dof-build/liblume3dof.so /tmp/broad-holdout
```

默认编译动态库；需要静态库时在 CMake 传 `-DLUME3DOF_BUILD_SHARED=OFF`。

## 实验摘要

在 BROAD 公开光学动捕数据集（11 段主集 710,771 样本 + 8 段留出集 562,670 样本，[Laidig et al., 2021](https://doi.org/10.3390/data6070072)）上对照独立实现的 Mahony-P 与旧版 0.75°/s 零偏门槛，并注入消费级 MEMS 常见出厂零偏。下表为各段运动期间 p95 误差的中位数（仅在 t=0 对齐一次初始航向，过程不再按真值回正）：

| 数据集与注入出厂零偏 | lume3dof（倾斜 / 航向 p95） | 旧 0.75°/s 门槛（倾斜 / 航向 p95） | Mahony-P（倾斜 / 航向 p95） |
|---|---:|---:|---:|
| 主集 11 段 · 0.00°/s | 1.13° / 4.67° | 1.13° / 4.67° | 2.44° / 33.81° |
| 主集 11 段 · 1.12°/s | 1.13° / 5.48° | 4.04° / 47.72° | 2.95° / 47.48° |
| 主集 11 段 · 1.80°/s | 1.14° / 7.05° | 3.20° / 165.37° | 2.90° / 165.53° |
| 主集 11 段 · 2.38°/s | 1.10° / 7.05° | 6.33° / 165.37° | 4.54° / 165.24° |
| 留出 8 段 · 0.00°/s | 0.78° / 6.09° | 0.78° / 6.09° | 2.24° / 49.46° |
| 留出 8 段 · 1.80°/s | 0.78° / 8.78° | 2.83° / 173.31° | 2.71° / 173.32° |

跨平台实测（同一段 102,678 样本二进制回放，每平台连续跑 5 轮）：

- Linux x86-64（GCC 13.3）：16 项自测与 ASan/UBSan 通过；单次 `lume3dof_update` 均耗中位 0.236 µs（范围 0.173–0.522 µs）。
- macOS ARM64（AppleClang 21）：16 项自测、静态库与 ASan/UBSan 通过；与 Linux 最大角差 0.000003°；单次均耗中位 0.138 µs（0.135–0.143 µs）。
- RK3566 Android 11 ARM64（NDK 29，`liblume3dof.so` 25 KB）：16 项板端自测通过；与 Linux 最大角差 0.000003°；单次均耗中位 0.932 µs（0.895–0.991 µs），p99 落在 1 µs 桶。

完整逐段指标、延迟分布与实测限制见 [BENCHMARK.md](BENCHMARK.md)。

## 已知边界

- 仅靠六轴陀螺仪和加速度计，没有绝对北向参考，长期使用仍有缓慢航向漂移；极慢且持续的纯水平旋转在首次锁偏前与陀螺零偏在物理上不可区分。
- 零偏估计依赖自然使用中的短暂静置（约 1.5 s）；如果上电后持续剧烈运动且从未停顿，`LUME3DOF_BIAS` 不会置位。
- 剧烈平移段仍有尾部倾斜误差（BROAD 15 号剧烈平移段倾斜 p95 为 12.21°），快速转动段亦有尾部航向误差（08 号段 27.24°）。
- 惯性系重力低通的思路参考 [Laidig & Seel, VQF (2023)](https://doi.org/10.1016/j.inffus.2022.10.014)，本仓库为独立 C99 实现，不包含上游 VQF 代码，也没有把上游 VQF 或 x-io Fusion 的分数混入评测。
