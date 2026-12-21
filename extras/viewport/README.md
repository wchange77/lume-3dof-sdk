# 可选的水平视窗控制

编译本目录的 `lumi_view.c`，在渲染线程包含 `lumi_view.h`。这是独立的 C99 示例模块。它随源码和 CMake 安装目录交付，预编译的核心库仍然使用 ABI 1。每个视窗持有自己的状态，不在传感器回调与渲染线程之间共享可变结构。

```c
#include "lumi_view.h"
#include <math.h>

static lumi_view_state view = {0};

/* At render rate, after validating pose freshness and readiness. */
int follow(double t, double yaw_deg, int current_x, int travel, double px_per_deg) {
    int ok = lumi_view_step_v1(&view, sizeof view, t, yaw_deg,
                               current_x, travel, px_per_deg, 1.0);
    if (ok <= 0) return current_x;
    if (view.x == 0 || view.x == travel || fabs(view.x-current_x) >= 1.0)
        return (int)nearbyint(view.x);
    return current_x;
}
```

- 输入单调秒数、已回正的显示航向角（−180° 至 180°，左为正）、当前像素位置、最大可移动像素数和像素每度。最后一项 0 到 1 调整平滑和响应。不要将角速度预测或匀速修正重复叠加。
- 首帧、时间回退和超过 150 ms 的间隔会以当前像素重新起算。回正、换源、布局或模式改变时将结构清零，并提供新的起始像素。无效值会让结构失效。返回 −1 表示状态指针或结构大小不匹配，0 表示无效输入，1 表示正常更新，2 表示重新起算。
- 以相邻角差驱动画面，到达边界时丢弃多余行程。返回时从屏幕边缘开始，绝对角度与屏幕的对应关系会随之改变。需要固定世界坐标的应用请使用独立的绝对映射。
- 静看时视窗可以吸收每秒约 0.36° 以内的连续变化。短窗判断转动，往复微动暂时扩大保持区，边缘收窄到最多 0.22°。退出保持时只补回有限的起步角度。真实的极慢转头也可能受到抑制，持续大幅晃动可能触发跟随。此处理不改变四元数、设备设置、偏置或校准缓存。
- `tests/viewport_contract.c` 在 30、60、90、120、144 Hz 下验证两种方向的边界返回、跨 ±180°、低速叠加微动、时间中断和参数拒绝。它检查数值行为，不测量佩戴精度。
