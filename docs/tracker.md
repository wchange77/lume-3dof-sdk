# 实时跟踪接入

使用 Report 3 时，可选[三轴稳画](../extras/viewport/pose.md)。仅在应用的显示路径启用，单独保留未修正的姿态。

一个采集线程独占一个实例。换设备、换模式或换标定基准时销毁旧实例。主机负责 HID 读写，库本身不下发命令或写磁盘。

```c
#include <lume3dof_tracker.h>
#include <stdio.h>

int process_packet(lume3dof_tracker *tracker, const uint8_t *bytes,
                   size_t length, uint64_t monotonic_ns) {
    lume3dof_tracking frame;
    int rc = lume3dof_tracker_push(tracker, bytes, length, monotonic_ns, &frame);
    if (frame.flags & LUME3DOF_TRACK_REJECTED) puts("rest check failed");
    if (frame.flags & LUME3DOF_TRACK_RESTARTED) puts("new orientation segment");
    if (frame.flags & LUME3DOF_TRACK_STALE) puts("orientation stopped updating");
    if (rc != LUME3DOF_OK) return rc;
    if (frame.flags & LUME3DOF_TRACK_LEARNED) puts("new host bias");
    if (frame.flags & LUME3DOF_TRACK_VERIFIED) puts("stable firmware stream");
    printf("%.6f %.6f %.6f\n", frame.yaw, frame.pitch, frame.roll);
    return 0;
}
```

1. 调用 `lume3dof_tracker_create(LUME3DOF_TRACK_RAW7)` 并检查返回值。其他模式按硬件协议替换枚举。核验 `lume3dof_tracking_size()` 与本地结构体大小。零偏种子单位为度每秒，加速度种子单位为 g。可信的旧值必须来自同一设备、固件、协议和算法。未确认的厂值不授予信任。
2. 可选择开启 `lume3dof_tracker_set_hold(t,1)` 和 `lume3dof_tracker_set_stationary_trim(t,1)`。两个开关默认关闭。临时修正要求保持已开启。只在用户确认眼镜放稳后请求 `lume3dof_tracker_request_rest(t,1)`。持续至少 3 秒，每秒至少 350 个有效样本。应用还应限制总时长，固件姿态初次收敛时可能需要较长等待。设为 0 可以取消。
3. 每个逻辑报告调用一次 `process_packet`。Windows 已确认接口的单次读取可先调用 `lume3dof_hid_windows_payload_length(data,n,descriptor_bytes,expected_id)`，返回 0 时拒绝该报文。保留对畸形输入的统计。离线文件和未知来源不要自行截断。用单调时钟计量有效姿态年龄，超过 50 毫秒冻结界面并标为不可用。
4. `wxyz` 是未做显示保持的姿态估计。`yaw/pitch/roll` 和 `yaw_rate_dps` 是显示用角度与速率。请只在 `LEARNED` 事件时保存 `bias_dps`。`trim_dps` 是当前临时修正，移动或坏帧后停止更新，重启后清零。数组不可合并后写入长期缓存。`HELD` 只说明显示暂停随动，`ADJUSTING` 表示仍在更新临时项。
5. `lume3dof_tracker_restart` 只适用于相同基准的中断恢复，用户仍需重新对正画面。关闭时调用 `lume3dof_tracker_destroy(t)`。

即使用户确认放稳，低噪声恒速转动仍可能与零偏混淆。极慢转动可能被保持阈值抑制。输入报告没有磁北、视觉定位或绝对航向信息，不能凭一段静止试验推断全天误差。

## 收到数据后，怎样判断可以跟踪

分别记录收包时间、有效帧时间和姿态变化时间。三者都使用主机单调时钟。坏包只能更新收包计时。

| 输入 | SDK 行为 | 应用需要做什么 |
| --- | --- | --- |
| R3 四元数连续相同 | 超过 100 毫秒后返回 `BAD_TIME` 和 `STALE` | 停用旧姿态，等待有效变化 |
| R3 停更后出现有效变化 | 当前帧可带 `RESTARTED` | 清除旧显示历史，重新确认连续性 |
| R2 传感器字段全零 | 即使计数递增、校验正确也会拒绝 | 不计作静止，不用于标定 |
| R2 单位尚未确认 | 返回 `NOT_READY` 和 `PENDING` | 继续采样，不发布姿态 |

R3 比较报文偏移 4 至 19 的 16 个字节。不要用整个包、归一化后的四元数或屏幕位置代替。计数器可以变化，显示保持也可以使画面静止。比如在 500 Hz 下，完全相同的姿态可能先连续返回 51 次成功。首包或一次成功都不足以证明跟踪已就绪。

以下是一组应用层示例。用于已核对格式的高频 R3 设备，阈值要按设备实测。

- 在同一连续段中，观察至少 100 毫秒且速率至少 250 Hz。要求至少 40 次相邻有效四元数发生变化。两值交替也会增加计数，仍需另查异常。
- 超过 50 毫秒没有有效姿态时停用画面跟踪。断流、姿态失效或速率不足时，清空这一段的计时、帧数和变化次数。
- 连接恢复后，重新检查当前设备和姿态。用户确认跟踪恢复前，避免反复写设备或自动切换报文类型。

这些就绪条件由应用实现。SDK 不会自动打开传感器、重置 USB 或创建屏幕。参见[启动回归测试](../reports/startup.md)。

## 头部坐标和回正

传感器坐标为右手系，+X 向右、+Y 向前、+Z 向上。按 Z、X、Y 顺序分解，左转偏航为正，抬头俯仰为正。将显示角与未保持的四元数分开处理。首次佩戴及用户面向正前方时在采集线程调用 `lume3dof_tracker_request_center(t)`。下一份有效姿态会报告 `LUME3DOF_TRACK_CENTERED`。启用后，重新连接造成的会话重建需要再次请求。会话内的断流、静置验证成功或检测到拿起眼镜时会更新中立姿态。渲染器在该事件时清空旧滤波状态。回正不会改写传感器四元数或校准。

回正按水平耳轴和重力方向处理传感器固定倾角。已测试初始方向 57°、安装俯仰 48° 和多轴复合转动。接近竖直方向时水平航向不唯一，预测速率会停用。自由空间渲染请使用四元数。该坐标约定要求佩戴方向和传感器左右轴一致。

## 静止保持的取舍

原始陀螺路径每 0.5 秒检查相对显示参考的平均角速度。在重力轴上超过 0.032°/s 或三轴合成超过 0.10°/s 时，不允许重新进入保持。横向残差在 0.032 至 0.10°/s 之间时，至少观察 2 秒，要求各窗口平均重力方向与起始方向相差不超过约 0.05°。一般重新进入需至少 1 秒。运动、拒绝帧和缺失报告会中断静止证据。固件姿态路径用单独的角度判断。

保持会延后显示极慢动作。以一次静置录制为底叠加绕重力轴的匀速信号，正负 0.05°/s 约 0.74 秒后解除，正负 0.02°/s 在约 12 秒内均未解除。这是单条录制的回放结果，不能作为所有设备的阈值承诺。精细跟踪可关闭显示保持并使用未保持的四元数。

## 匀速慢滑修正

0.4.0 新增两个函数和一个事件位。公开结构大小与 ABI 1 保持不变。使用新 API 必须一起更新动态库。

```c
lume3dof_tracker_set_hold(t, 1);
lume3dof_tracker_set_yaw_guard(t, 1);
/* In the acquisition thread after a successful push */
if (frame.flags & LUME3DOF_TRACK_YAW_CORRECTED) {
    double removed = lume3dof_tracker_yaw_correction_dps(t);
    printf("removed=%+.4f deg/s\n", removed);
}
```

- SDK 初始关闭。每个跟踪器独立判断。只在可信 RAW7 会话中启用，静置标定、普通保持或零偏微调进行期间不会叠加这一修正。其他流不生效。
- 检查最近 12 个连续的半秒窗口。要求传感器与主机时间相符、每窗至少 175 个有效样本、平均重力方向稳定，航向连续同向且斜率绝对值在 0.035 至 0.32°/s 之间。逐窗比较重力方向的角速度、斜率波动和累计角度偏差。短段、一对样本或仅有平均速度不足以触发。
- Report 7 磁场只用于拒绝不可信的候选。检查更新次数和场强波动，并用垂直于重力的磁场分量排除可能的水平旋转。金属环境、缺失或固定的磁场量测都可能使修正不可用。设备的磁力计没有提供经过标定的绝对航向。
- 只扣除后续的显示偏航增量，同时修正用于预测的偏航速度。开始识别前的位移不会回放或突然撤销。输出角度、速度已经扣减，应用不能再扣一次。四元数、俯仰、侧倾、静置零偏、临时微调与持久化规则保持独立。
- 坏帧、缺帧、断流、回正、标定请求、停止保持、关闭开关或明显运动都使旧证据失效。再次启用需要新的证据。微小变化可能要到下一次窗口评估才能识别。
- 方向和速度都相同的真实慢转与漂移可能不可分辨。禁用函数参数传 0 即可解除此项。此功能不授予可信误差上界，也不保证用户佩戴时的精度。
