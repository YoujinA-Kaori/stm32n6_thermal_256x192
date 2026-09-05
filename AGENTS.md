# 纯热像分支 Agent Notes

适用分支：thermal-only-before-visible。2026-09-05 按源码整理。
当前功能见 [README](README.md)，旧记录见 [历史归档](docs/history/agent-notes-before-2026-09-05.md)。历史方案不作为当前指令。

## 工作约束

- 先理解现有实现，最小可验证修改。只检查时不改源码，不无故重构，不默认 CubeMX 全量覆盖人工集成代码。
- 本分支 Tiny1C 走 DCMIPP Pipe0；没有 main 的 IMX219、DCMI/HPDMA 热像迁移和可见光 YOLO 路径。
- USART1 为 2000000 baud，TEMP14 128×96，周期 200 ms（目标 5 fps）；不要直接套用 main 的 6M / 67 ms。
- Y14 必须右移 2 位，然后查高/低增益校正 LUT。温度单位 kelvin×16。
- 极值合并进解包循环，序列号保护快照，extrema_update_thread 与 GUI 叠加均为 125 ms。
- 不恢复后台 VDCMD 极值查询，不新增扫描共享温度帧来替换快照。
- 保留 VDCMD mutex 和 I2C4 bus mutex；BQ27441 1000 ms 后台读取，GUI 只读缓存。
- IR 保留模组原生图像，普通 GUI 图像区 432×324，全屏 640×480；512×384 是中间预览源。
- FileX 保留按需挂载，避免开机主动扫描 SD。文件模式用 GUI/WEB 持有位，退出及超时恢复保留；Base64 分块 1536 byte。
- 中文标签显式挂 lv_font_thermal_cn_18，新汉字通过 tools/gen_lvgl_subset_font.py 生成，先确认 Python 有 Pillow。源码 UTF-8，不回退到大中文字体全局挂载。
- 工程修改落在 .project/.cproject 等源配置，不手改 Debug/Release 生成清单作为最终方案。
- 区分静态实现、构建和硬件验证，不把目标帧率/历史产物/模组标称精度写成实测。

## 热像 AI 的实际不一致

app_threadx.c 中 CFG_THERMAL_AI_ENABLE=1，期望 256×192 输入、32×24×8 输出；检入 thermal.h 和默认 dataset_config.json 仍为 160×120、20×15×8。不能宣称已关闭，也不能宣称当前部署已成功。

保留运行时 LL_Buffer_len 输入输出长度检查，不通过改头文件宏或删除检查来绕过不一致。
后续模型替换须核对输入输出、类别、归一化、方向、权重大小/地址/签名、runtime/compiler 和生成代码；兼容模型优先替换模型资产，不重生成整个 MCU 工程。详见 thermal_ai/docs/CUBEAI_BOARD_PREP.md。

## 验证

在 STM32CubeIDE/Appli/Release 下可执行 mingw32-make all -j2（需先生成 makefile 并具备工具链）。本轮只整理文档，没有新构建或上板结果。
