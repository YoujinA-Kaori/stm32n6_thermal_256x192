# STM32N6 YOLOv8n NPU deployment

This directory is the only AI deployment path used by the application. It
contains the STM32N6 Neural-ART configuration, generated network, official ST
runtime snapshot, and external-weight image for the visible-camera YOLOv8n
detector. The retired thermal-AI network is not part of this build.

## Fixed tool and reference baseline

- ST Edge AI Core `2.0.0-20049`
- STM32Cube.AI `10.0.0`
- Neural-ART compiler `atonn 1.0.0-16`
- Runtime: exact `x-cube-n6-ai-hand-landmarks` `v1.0.0`
  `NetworkRuntime1000` / LL_ATON snapshot
- Generation entry point:
  `D:\STEdgeAI\2.0\Utilities\windows\stedgeai.exe`
- Official object-detection behavior: YOLOv8 maximum-class filtering followed
  by class-wise NMS

The generation profile follows ST's official hand-landmarks example. The
memory regions are adapted to this board's existing display and dual-camera
layout.

## Selected model

- Source:
  `yolo/pc_runs/common9_yolov8n_320_w0/weights/best_saved_model/best_full_integer_quant_direct_all576_per_tensor.tflite`
- SHA256:
  `0E105890AF20B820683F7A6A309BB6FCCE7506CF68D1595DAE2A6B27299EFD6B`
- Input: `1 x 320 x 320 x 3`, INT8, scale `1/255`, zero point `-128`
- Output: `1 x 13 x 2100`, INT8, scale `0.0077901273`, zero point `-117`
- Classes:
  `capacitor`, `resistor`, `ic`, `connector`, `diode`, `transistor`,
  `led`, `inductor`, `switch`
- Preprocessing: calibrated RGB565 visible frame -> RGB INT8, aspect-preserving
  `320 x 240` resize with `(114,114,114)` padding to `320 x 320`
- Runtime thresholds: confidence `0.25`, class-wise NMS IoU `0.45`,
  maximum 10 displayed detections

## Memory map

- Network weights: xSPI2 from `0x71000000`, 3,052,257 bytes
- Network external activations: xSPI1 HyperRAM from `0x90800000`,
  2,048,000 bytes
- NPU SRAM activations: RAM3 through RAM6, 1,817,600 bytes
- Total activations: 3,865,600 bytes
- Existing GUI, camera, preview and fusion `.EXTRAM`:
  `0x90000000` through `0x9071D180`
- Guard gap before NPU activations: `0xE2E80` bytes

The visible camera keeps the former central 1280x960 sensor field, disables
the IMX219 2x2 binning, and sends 1280x960 RAW10 to DCMIPP Pipe1. Pipe1
downsizes this once to 800x600 RGB565. The visible GUI canvas is 640x480,
while fusion and YOLO consume the same 800x600 camera output. The Tiny1C
DCMI/HPDMA path is unchanged.

## GUI AI switch

- OFF: the YOLO thread stays idle and cached boxes are cleared immediately.
- ON from IR: the GUI changes to VIS, validates the weights at `0x71000000`,
  then starts inference on new visible frames. The minimum start-to-start interval is 50 ms (CFG_YOLOV8N_MIN_INTERVAL_MS), not a fixed 4 Hz loop or a guaranteed 20 fps. Actual throughput depends on camera frames, inference time and scheduling.
- ON in VIS or MIX: the current camera mode is preserved.
- Missing weights are reported as `YOLO NO W`; the switch cannot program
  absent weights and the weight HEX still has to be flashed once.

## Generated files

- Network source: `generated/yolov8n.c`
- Epoch-controller blobs: `generated/yolov8n_ecblobs.h`
- Weight image: `generated/yolov8n_atonbuf.xSPI2.hex`
- Raw weight SHA256:
  `58B1D46E03FB6D44001310D9D0F5CB70E9A0DEFAB987100A223985876D4F7FBB`

## Programming

Program only these two non-FSBL images:

1. Application:
   `STM32CubeIDE/Appli/Release/stm32n6_thermal_256x192_Appli.hex`
2. YOLOv8n weights:
   `yolo/npu/generated/yolov8n_atonbuf.xSPI2.hex`

The weight HEX already targets `0x71000000`. Do not mass-erase and do not
erase or reprogram the existing FSBL.

UART TEMP14 transmission yields during inference through the UART/AI scheduling mutex. Enabling AI can reduce live-stream throughput. These are source-verified settings, not fresh board measurements.
