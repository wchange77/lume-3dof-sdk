# 实时跟踪接入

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
