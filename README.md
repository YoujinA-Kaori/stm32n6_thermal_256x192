# STM32N6 双摄热像与 AI 辅助分析终端

基于 STM32N647、Tiny1C 256×192 热像模组、IMX219 可见光摄像头和 ThreadX。支持 IR / VIS / MIX 显示、温度流、可见光 PCB 元器件检测、触控操作、本地截图和 Web 导出。

本文于 2026-09-05 按源码核对。下列频率是配置或调度目标，不代表本次上板实测；本次文档整理未重新编译、烧录或进行硬件验收。

## 分支定位

- main：当前双摄、可见光 YOLO、6M 温度流。
- thermal-only-before-visible：纯热像、2M 温度流、热像模型接入代码；模型配置一致性限制见该分支 README。
- 两个分支分别维护，不能将采集接口、AI 资产和串口参数互相套用。

## 当前数据链路

| 路径 | 当前配置与处理 |
|---|---|
| Tiny1C | Image + Temperature，256×384×2 byte 组合帧；上半 YUYV，下半 packed Y14 |
| 热像采集 | DCMI + HPDMA；实现见 Tiny1C BSP 和 `Appli/Core/Src/dcmi.c` |
| 温度处理 | 小端 16 位字右移 2 位，再按高/低增益 LUT 校正，生成 256×192 temp14 |
| 热像预览 | 模组原生图像转 RGB565，先做 2×展开；IR 主链不使用 MCU 温度伪彩替代模组图像 |
| 可见光 | IMX219 1280×960 RAW10、双 lane CSI-2，配置 15 fps；DCMIPP Pipe1 输出 800×600 RGB565 |
| GUI | LVGL 800×480；普通图像区域 432×324，全屏图像区域 640×480 |
| 融合 | 独立线程生成 256×192 融合帧；温度引导混合与可见光边缘保护 |
| UART | USART1 + GPDMA1，6000000 baud，128×96 TEMP14；常规发送间隔 67 ms |
| AI | 可见光 YOLOv8n INT8，Neural-ART；输入 320×320×3，输出 13×2100，9 类 |
| 存储 | FileX + SDMMC2 + SD NAND，按需挂载，BMP 截图和图库 |
| 电量 | BQ27441 后台轮询，周期 1000 ms，GUI 读取缓存 |

## 温度与双摄边界

- `temp14 / 16.0 - 273.15` 得到摄氏度；这里的 temp14 已解包并经过工程 LUT 校正。
- 中心/高低温和坐标在解包循环中计算，以序列号保护快照发布；极值线程与 GUI 叠加刷新周期均为 125 ms。
- 当前不再持续调用模组 VDCMD 查询极值；VDCMD 互斥及共享 I2C4 总线互斥仍须保留。
- LUT 校正不等于逐像素执行 `libirtemp temp_correct()`，也不证明整机绝对测温精度。参见[温度说明](temperature_compensation_formula.md)。
- 双摄是独立采集、最新完成帧的软件近似配对，无共同曝光触发；移动目标和不同距离可能出现错位。
- 配准默认值：scale=640，X=29，Y=-7，rotation=3，水平/垂直翻转=0；这些是工程参数，不是通用标定值。
- 当前定位为元器件检测和热分布辅助观察，不宣称已完成器件级自动故障诊断。

## AI 状态

当前应用 AI 路径为 `yolo/npu/`，运行时为 `Appli/Core/Src/yolov8n_runtime.c`。旧 `ExtMemLoader/X-CUBE-AI/App/thermal*` 是历史热像模型资产，不作为当前应用 AI 路径。

- AI 由 GUI 开关启用，初始关闭；缺少外部权重时不能仅靠开关恢复。
- 最小推理起始间隔为 50 ms，同时受新帧、实际推理耗时和调度限制；不是固定 4 Hz 或保证 20 fps。
- 推理期间 UART 实时流会让出发送机会；打开 AI 后不能承诺 UART 仍保持约 15 fps。
- 模型输入、量化、内存、烧录路径见 [NPU 部署说明](yolo/npu/README.md)。
- 已有本地 INT8 测试记录 mAP50 约 37.87%、Recall 约 36.06%；这些是既有 PC 测试结果，不是本次板端实测或自动诊断准确率。

## Web 和串口

当前固件推荐：

```powershell
python -m pip install -r thermal_web_6m/requirements.txt
python thermal_web_6m/app.py
```

打开 http://127.0.0.1:8000 。使用支持实际 6 Mbaud 的 USB-UART 适配器，连接 USART1 TX/RX/GND；COM 号按设备管理器选择，同一串口只能由一个程序占用。

| 工具 | 默认值与用途 |
|---|---|
| [thermal_web_6m](thermal_web_6m/README.md) | 6000000，匹配当前固件 |
| [thermal_web](thermal_web/README.md) | 保留 2000000 兼容默认；连接当前固件需传 `--baud 6000000` |
| [串口解析工具](thermal_tools_usage.txt) | 默认 6000000；保存 128×96 payload |

Web 实时流是温度数据，浏览器据此着色，不包含可见光实时视频。文件事务暂停 TEMP14，支持列出及下载板端截图；退出文件模式且所有持有位释放后恢复实时流。首次存储访问失败时，可先进入板端图库后重试，这只是既有操作经验，不代表首次访问已完成可靠性验收。

## 构建与烧录

在 STM32CubeIDE 导入工程，刷新 Appli，重新生成对应配置后构建。已生成 makefile 时：

```powershell
cd STM32CubeIDE/Appli/Release
mingw32-make all -j2
```

应用 HEX：`STM32CubeIDE/Appli/Release/stm32n6_thermal_256x192_Appli.hex`。
YOLO 权重 HEX：`yolo/npu/generated/yolov8n_atonbuf.xSPI2.hex`。

构建依赖本机工具链、ST 运行时和匹配模型资产；不能把存在旧 HEX 当作当前源码已构建。烧录保留现有 FSBL，参见 NPU 文档。工程配置修改应落在 `.project/.cproject` 等源配置，不手改 Debug/Release 生成清单作为最终方案。

## 文档与源码入口

- [维护约束与线程职责](AGENTS.md)
- [IMX219 驱动](STM32CubeIDE/Appli/BSP/IMX219/README.md)
- 热像尺寸：`Appli/Core/Inc/thermal_project_config.h`
- 可见光尺寸：`Appli/Core/Inc/app_camera_resolution.h`
- 线程、融合、UART：`Appli/Core/Src/app_threadx.c`
- 温度解包和校正：`STM32CubeIDE/Appli/BSP/Tiny1C/tiny1c_thermal_app.c`
- [历史调试记录](docs/history/agent-notes-before-2026-09-05.md)：仅供追溯，不代表当前方案。

后续验收重点：纯工程配置构建、实际帧率与端到端延迟、测温误差、长时间并发运行、存储及摄像头异常恢复。
