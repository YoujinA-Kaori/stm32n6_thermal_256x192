# STM32N6 Tiny1C 纯热像终端

本分支为 `thermal-only-before-visible`，基于 STM32N647 + Tiny1C 256×192 + ThreadX。双摄 IMX219 / YOLOv8n 与 6M 温度流位于 `main`，不能将 main 的采集接口、模型和波特率直接套用到本分支。

2026-09-05 按本分支源码整理；本次只改文档，未重新构建或上板测试。

## 当前功能与配置

| 项目 | 本分支实现 |
|---|---|
| 采集 | Tiny1C Image + Temperature，DCMIPP Pipe0，256×384×2 byte 组合帧 |
| 图像 | 上半 YUYV -> RGB565，模组原生伪彩，2×展开为 512×384 预览源 |
| 温度 | 下半 packed Y14 小端字右移 2 位，再做高/低增益 LUT 校正，256×192 temp14 |
| GUI | 800×480 LVGL；普通图像区 432×324，全屏图像区 640×480 |
| 温标 | 解包循环计算中心/高低温及坐标，以序列号快照发布；读取和叠加周期 125 ms |
| UART | USART1 + DMA，2000000 baud；200 ms 发送周期，目标约 5 fps |
| 实时 payload | 128×96、小端 uint16、24576 byte，由 256×192 校正温度帧 2×2 平均降采样 |
| 存储 | FileX + SDMMC2 + SD NAND；按需挂载、截图、图库、UART 导出 |
| 电量 | BQ27441，I2C4 共享互斥，1000 ms 后台更新 |
| 热像 AI | 已有接入代码，但应用与检入模型尺寸不一致，详见下一节 |

帧率为配置目标，不是实测保证。文件模式暂停实时流，退出且持有位全部释放后恢复。文件协议包含 FILE_ENTER / FILE_EXIT / FILE_LIST / FILE_GET_LATEST / FILE_GET，当前 Base64 原始分块为 1536 byte，PC 从 RGB565 数据重建 BMP。

## AI 状态：配置尚未闭环

| 来源 | 当前内容 |
|---|---|
| app_threadx.c | CFG_THERMAL_AI_ENABLE=1；输入 256×192，网格 32×24，8 通道；期望 49152 / 6144 字节 |
| thermal.h / 检入网络 | 输入 160×120×1 INT8，输出 20×15×8 INT8；19200 / 2400 字节 |
| dataset_config.json | 默认 160×120，原始温度帧 38400 字节 |
| dataset_config_256x192_target.json | 256×192 迁移目标，标记 target_not_active |

因此不能再描述为“固件 AI 已关闭”，也不能把接入代码存在当成当前模型已可用。运行时有输入输出长度检查，尺寸不匹配将拒绝准备推理缓冲；本次没有修改代码来绕过检查。

当前训练工具只把 circuit_board_abnormal_hotspot 作为检测目标，正常板样本用于背景/误检抑制。后续需统一配置、原生数据、模型、权重及板端处理，并重新构建和实测。详见 [AI 说明](thermal_ai/README.md) 和 [板端接入](thermal_ai/docs/CUBEAI_BOARD_PREP.md)。

## Web 与工具

在项目根目录执行：

```powershell
python -m pip install -r thermal_web/requirements.txt
python thermal_web/app.py
```

打开 http://127.0.0.1:8000 ，选择实际串口。USB-UART 接 USART1 TX/RX/GND，需支持 2000000 baud；同一串口只能由一个程序占用。

```powershell
python tools/uart_temp14_parser.py --port COM3 --baud 2000000 --save-bin --save-pgm
```

COM3 为示例。保存的是 128×96 预览数据，不可直接输入默认 160×120 标注/训练配置，也不是原生 256×192 训练帧。

- [Web 使用](thermal_web/README.md)
- [串口工具](thermal_tools_usage.txt)
- [温度校正与库公式边界](temperature_compensation_formula.md)

## 构建与维护

CubeIDE 导入工程、Refresh Appli 并重新生成对应配置后构建。已有 makefile 时：

```powershell
cd STM32CubeIDE/Appli/Release
mingw32-make all -j2
```

修改工程源配置，不以 Debug/Release 生成清单手改作为最终方案；旧 HEX 不代表当前源码已通过构建。

保留 FileX 延迟挂载、VDCMD mutex、I2C4 bus mutex、中文子集字体与缓存维护。绝对测温误差、长时间运行和首次存储访问可靠性仍需实际测试。首次图库准备失败时可先进入板端图库后重试，这是既有操作经验。

源码入口：Appli/Core/Src/app_threadx.c、Appli/Core/Inc/thermal_project_config.h、STM32CubeIDE/Appli/BSP/Tiny1C/tiny1c_thermal_app.c。

[维护约束](AGENTS.md) · [历史记录](docs/history/agent-notes-before-2026-09-05.md)
