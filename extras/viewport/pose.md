# Report 3 的显示稳定

眼镜提供的是固件解算后的姿态。这个模块只处理画面，输入角度、四元数和标定参数保持原样。它没有外部航向参考。要测量动作，请保留跟踪器的原始输出。

## 选用哪一版

原有 v1 适合需要保留既有响应的调用方。v2 加入报文 3 的持续慢滑判断。两版的状态大小不同，不能混用。外部语言请核对 `lumi_pose_view_size_v2()`。切换版本时清空状态。

v2 在刚启动或明显转动后，分段检查偏航变化、俯仰和侧倾。若多段符合近似匀速慢滑，停止累加新的水平位移。估计的速度仅在当前显示会话内有效，不作为传感器偏置。明显转动后从当前位置继续，不补跳。较慢的真实转头与相同的匀速漂移可能无法区分。

绘制后反馈限幅位置和总行程。旧代次、超时和越界反馈会被忽略。若分线程，读取后先复制显示帧，再在同一把锁内反馈。边缘反馈用来保护向内的慢转，不能当成绝对航向。

## 接入

编译 `lumi_pose_view.c` 时把本目录加入头文件搜索路径。也可以直接链接 CMake 生成的静态库 `lume3dof_view`。该库同时提供普通视窗与固件视窗，两条路径只能选一条。原有核心库保持 ABI 1。

先用 `LUME3DOF_TRACK_POSE3` 创建跟踪器并确认设备协议。只把返回成功、已经就绪的 Report 3 姿态传入。首次启动、换设备、回正、重建连接或更换角度基准时都要更新代次。每张画布用独立的平移状态。切换显示模式或修改布局时清零平移状态，指定当前位置。

```c
#include "lumi_pose_view.h"
#include "lume3dof_tracker.h"

/* Example using a single owner for both input and presentation. */
static lumi_pose_view_v2 poses;
static lumi_pose_pan pan;

int on_pose(const lume3dof_tracking *t, uint64_t host_ns, uint64_t generation) {
    lumi_pose_frame f = {0};
    f.time_ns = host_ns;
    f.generation = generation;
    f.report = 3;
    f.held = (t->flags & LUME3DOF_TRACK_HELD) != 0;
    f.yaw = t->yaw;
    f.pitch = t->pitch;
    f.roll = t->roll;
    return lumi_pose_push_v2(&poses, sizeof poses, &f);
}

int draw(uint64_t now, double *x, double travel, double gain) {
    lumi_pose_frame f;
    uint64_t target = now > 3000000 ? now - 3000000 : 0;
    if (lumi_pose_read_v2(&poses, sizeof poses, now, target, &f) != 1)
        return 0;
    if (lumi_pose_pan_v1(&pan, sizeof pan, &f, now, *x, travel, gain) <= 0)
        return 0;
    *x = pan.x;
    /* Before any optional visual centering. */
    (void)lumi_pose_edge_v2(&poses, sizeof poses, f.generation, f.time_ns, *x, travel);
    /* Read f.pitch and f.roll for tilt and apply your own level reference. */
    return 1;
}
```

- 以上示例使用同一个线程。若采集和显示分开，写入与读取必须使用同一把锁。渲染线程得到一份完整的帧副本后再平移。不要把可变指针跨线程传递。
- 时间取同一主机的单调纳秒钟。角度用度，水平增益用像素每度，范围用像素。每帧保留小数，直到实际绘制。
- 运动识别同时参考转速、方向持续时间和偏移量。静看时忽略的角度不会在起步时补发。连续平移触发一次快速反向机会，往复微动不能无限延续它。
- 约 495 Hz 的输入可以先试提前 3 毫秒取样。只有同一代次的相邻有效帧才会插值，超过 8 毫秒就清空插值队列。超过 40 毫秒暂停累计。超过 50 毫秒禁止使用旧姿态。没有合适的两帧时使用最新鲜的有效样本，不向未来推算。
- 只有主动回正或首次启动才应把起始位置设为主屏。断线恢复沿用可见位置。超过 100 毫秒没有绘制时用调用者提供的位置重新起算。
- 真实极慢匀速转头和零偏可能不可区分。急剧的角度变化可能被当作姿态突变而忽略。稳定效果不能用于证明绝对方向或真实运动精度。

详细返回值见 [头文件](lumi_pose_view.h)。测试输入为合成轨迹，源码仓库中的测试路径为《tests/pose_view_contract.c》。
