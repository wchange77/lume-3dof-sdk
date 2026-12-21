# lume-3dof-sdk

**0.4.0 · C99 · ABI 1 · [MIT](LICENSE)**

为 AR 眼镜和头显提供三自由度姿态跟踪。输入惯性数据，输出四元数和显示角度。支持 Windows、macOS 和 Linux。

[实时接入](docs/tracker.md) · [C 示例](examples/basic_c.c) · [固件与双键读取](firmware/README.md) · [视窗稳像](extras/viewport/README.md) · [验证报告](reports/0.4.0.md)

## 快速开始

在仓库根目录运行以下命令。请先安装 CMake 和 C 编译器。完整测试还需要 Python 3。

```sh
cmake -S . -B ../lume-build -DCMAKE_BUILD_TYPE=Release
cmake --build ../lume-build --config Release
ctest --test-dir ../lume-build -C Release --output-on-failure
```

默认构建动态库。需要静态库时，在第一条命令末尾加 `-DLUME3DOF_BUILD_SHARED=OFF`。

## 选择接入方式

| 你有的数据 | 建议入口 | 使用条件 |
| --- | --- | --- |
| 加速度和角速度 | [姿态融合](include/lume3dof.h) | 统一单位和单调时间戳 |
| 原始 Report 7 | [实时跟踪](include/lume3dof_tracker.h) | 确认放稳后再学习零偏 |
| 常规 Report 2 | [报文解码](include/lume3dof_hid.h) | 先确认单位，避免重复扣偏 |
| 固件 Report 3 | [四元数解码](docs/tracker.md) | 独立使用，监测超时和冻结 |
| 摘戴与回正 | [佩戴检测](include/lume3dof_wear.h) | 每副眼镜单独维护状态 |

应用负责 USB 通信和设备身份核对。切换眼镜或协议时请重建跟踪状态。

六轴传感器无法独立确定绝对航向。匀速慢转可能被当作漂移。偏航修正默认关闭，视窗稳像单独编译。测量请使用原始姿态输出。

[坐标、标定与回放](docs/integration.md) · [光学基准测试](BENCHMARK.md) · [0.3.0 验证记录](reports/0.3.0.md)

## 开发历程

| 阶段 | 进展 |
| --- | --- |
| 01 · 0.2.0 | 发布六轴姿态库和佩戴检测 |
| 02 | 收紧静止学习，断流后保留零偏 |
| 03 | 接入原始报文，避免重复扣偏 |
| 04 | 记录双音量键读取固件的方法 |
| 05 | 说明原始数据流配置和恢复步骤 |
| 06 | 用帧序号和主机时钟修正计时 |
| 07 · 0.3.0 | 校验报文，分离标定和实时跟踪 |
| 08 | 核对三平台构建与回放结果 |
| 09 | 独立解码固件四元数 |
| 10 | 界定固件姿态兼容模式的能力 |
| 11 | 统一会话跟踪，处理 Windows 尾部填充 |
| 12 | 修正复合转头和安装倾角回正 |
| 13 | 放回桌面后重新识别静止 |
| 14 · 0.4.0 | 增加可选偏航修正，保留原始姿态 |
| 15 | 限制屏外位移，核对温度字段 |
| 16 | 整理接入示例、验证记录和版本历程 |
