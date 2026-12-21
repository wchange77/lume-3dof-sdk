# 主屏轻吸附

按需启用，默认关闭。只在多屏的佩戴稳像模式使用。它接收视窗横坐标，不写传感器姿态、水平参考、零偏或缓存。

## 接入

在渲染线程为每个视窗保存独立的零初始化状态。先按原方案算出画面左边界，再调用一次本函数。报文 3 可使用 `lumi_pose_pan_v1`，其他佩戴路径使用 `lumi_view_step_v1`。两者不叠加。

```c
#include "lumi_center.h"

double present(lumi_center_state *state, double seconds, double input,
               double home, double travel, double width, double gain,
               int enabled) {
    double x;
    int rc = lumi_center_step_v1(state, sizeof *state, seconds, input,
                                home, travel, width, gain, enabled, &x);
    return rc == 1 ? x : input;
}
```

- 时间为单调秒。传入未吸附的连续像素位置，勿把本次绘制位置写回跟踪器。
- home 是主屏居中时视窗左边缘的位置。双屏时它可以等于零或最大行程。
- travel 是最大行程，width 是视窗宽度，两者单位为像素。gain 为每度像素数。
- 重连、回正、换源时将状态清零。缺帧时先保留最后一幅画面。布局、增益、时间倒退或超过 100 毫秒的间隔会重置。
- 参数有效时返回 1。禁用时清除状态并原样返回输入。无效输入返回 0，结构大小不符返回 −1，失败时不写输出。

## 手感和限制

移出约半个视窗后，回到主屏附近停稳 0.2 秒，再用 0.2 秒平滑对齐。范围取半度和视窗宽度 1.25% 中较小者。下一次转头只随实际移动消除辅助位移，静止时不补发运动。

不会自动把远处的副屏拉回正中。转到边缘后仍会丢弃屏外行程。头转回原角度但画面远离主屏时，轻吸附不会强行消除大偏差。极慢动作和静止可能混淆，建议按个人习惯选择。

[回归测试](../../tests/center_contract.c) · [佩戴稳像](integration.md) · [固件姿态](pose.md)
