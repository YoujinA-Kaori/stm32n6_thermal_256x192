# stm32n6_thermal Agent Notes

2026-09-05 按当前源码整理。功能与参数总览见 [README](README.md)。旧记录已完整移至 [历史归档](docs/history/agent-notes-before-2026-09-05.md)，其中的旧方案不作为当前指令。

## 工作原则

- 先读当前实现，最小可验证改动；用户要求只检查时不得改源码。
- 使用既有 HAL、ThreadX 和工程命名风格，避免无必要重构与动态分配。
- 区分源码实现、构建通过与上板实测；不得把配置频率、旧产物或模组标称精度写成当前实测。
- 改外设、分辨率、线程、内存和协议时整体核对依赖；不默认用 CubeMX 全量重生成覆盖人工集成代码。

## 当前链路及约束

- Tiny1C：DCMI + HPDMA 接收 256×384 组合帧。上半 YUYV 原生图像，下半 packed Y14。
- 温度：右移 2 位解包，再查高/低增益校正 LUT。中心和极值在同一循环计算，序列号保护快照。
- 不恢复后台 VDCMD 极值轮询，不另起线程扫描不断更新的共享温度帧作为替代。
- 保留 Tiny1C VDCMD mutex 和 I2C4 bus mutex。IMX219、BQ27441 等共用 I2C4；GUI 不直接轮询电池。
- IR 保留模组原生图像；MIX 是独立融合线程的温度引导融合。不要把两者混为 MCU 本地伪彩。
- IMX219：1280×960 RAW10 -> DCMIPP Pipe1 -> 800×600 RGB565；统一尺寸入口为 app_camera_resolution.h。
- GUI 普通预览 432×324，全屏 640×480。保留独立帧缓冲及刷新/缓存维护约束，变更必须评估 RAM 和带宽。
- 双摄按最新完成帧近似配对，不宣称硬件帧同步；默认配准 scale=640、X=29、Y=-7、rotation=3、H/V flip=0。

## 线程职责

| 线程 | 职责/配置 |
|---|---|
| thermal_thread | Tiny1C 启动、采集处理 |
| gui_thread | LVGL、触摸、预览和叠加；叠加周期 125 ms |
| uart_stream_thread | 128×96 TEMP14、USART1 DMA；常规间隔 67 ms |
| uart_command_thread | 文件模式命令、图库导出 |
| extrema_update_thread | 每 125 ms 读取温度快照，不查模组极值 |
| battery_thread | 每 1000 ms 更新 BQ27441 缓存 |
| imx219_thread | 启动/恢复和 AE/AWB；控制循环 250 ms |
| fusion_thread | 256×192 融合帧生成与发布 |
| yolov8n_thread | GUI 启用后执行 NPU 推理；最小起始间隔 50 ms |

线程创建和优先级以 app_threadx.c 为准。保留 UART/AI 调度互斥；推理和文件模式会影响实时温度流，不承诺固定帧率。

## AI 维护

- 当前唯一应用 AI 部署目录：yolo/npu；运行时：Appli/Core/Src/yolov8n_runtime.c。
- 当前是可见光 YOLOv8n，输入 INT8 320×320×3，输出 INT8 13×2100，9 类，最多显示 10 框。
- 旧 thermal 网络、160×120 grid detector 及旧 thermal_atonbuf 不是当前模型替换目标。
- 换模型先核对输入输出形状、类别顺序、scale/zero point、权重地址、runtime/compiler 版本和内存布局。
- 兼容模型优先替换模型资产；不默认重新生成外设、main.c、app_threadx.c 或整个 CubeMX 工程。
- 生成代码与量化成功不等于板端输出已验收；检查实际权重、前后处理和 PC/板端一致性。

## 存储、协议与界面

- FileX 延迟挂载：开机只做轻量初始化，首次截图/图库再准备 SD，不恢复启动主动扫描。
- 截图位于 /THERMAL，THMxxxxx.BMP；文件流以 RGB565 分块 Base64 传输，PC 重建 BMP。
- 文件模式采用 GUI/WEB 持有位；所有持有位释放后恢复 TEMP14，保留 Web 超时释放。
- 当前串口 6000000、20 字节头、128×96、24576 字节 payload。2M Web 目录为兼容版本，不改成与说明不一致的默认值。
- 中文使用 lv_font_thermal_cn_18，新增标签显式挂字体；新汉字用 tools/gen_lvgl_subset_font.py 生成子集。
- 中文源文件 UTF-8，不恢复 SourceHanSerif 大字体全局挂载。运行字体脚本前确认 Python 有 Pillow。

## 构建与验证

- 工程级配置优先，禁止以手改 Debug/Release 生成清单作为最终方案。
- 字体文件已在 .project 登记；当前构建是否成功需本轮实际检查，不沿用历史构建结论。
- 常见命令：在 STM32CubeIDE/Appli/Release 下执行 mingw32-make all -j2。
- 避免 mass erase 或覆盖现有 FSBL；按 yolo/npu/README.md 区分应用和权重。
- 修改后同步相关文档，第三方许可证、厂商文档和生成报告不手动改写为项目状态说明。
