/**
  ******************************************************************************
  * @file    yolov8n_runtime.h
  * @brief   STM32N6 Neural-ART runtime wrapper for the visible-light YOLOv8n.
  ******************************************************************************
  */

#ifndef YOLOV8N_RUNTIME_H
#define YOLOV8N_RUNTIME_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#define YOLOV8N_INPUT_WIDTH             320U
#define YOLOV8N_INPUT_HEIGHT            320U
#define YOLOV8N_CLASS_COUNT             9U
#define YOLOV8N_TOTAL_BOXES             2100U
#define YOLOV8N_MAX_DETECTIONS          10U
#define YOLOV8N_CANVAS_WIDTH            640U
#define YOLOV8N_CANVAS_HEIGHT           480U

typedef enum
{
  YOLOV8N_STATUS_OK = 0,
  YOLOV8N_STATUS_INVALID_ARGUMENT = -1,
  YOLOV8N_STATUS_INVALID_NETWORK_IO = -2,
  YOLOV8N_STATUS_WEIGHTS_MISSING = -3,
  YOLOV8N_STATUS_NPU_FAULT = -4
} yolov8n_status_t;

typedef struct
{
  int16_t offset_x;
  int16_t offset_y;
  uint16_t scale_permille;
  uint8_t rotation_quadrants;
  uint8_t flip_horizontal;
  uint8_t flip_vertical;
} yolov8n_view_transform_t;

typedef struct
{
  uint8_t valid;
  uint8_t class_id;
  uint16_t confidence_permille;
  uint16_t x_min;
  uint16_t y_min;
  uint16_t x_max;
  uint16_t y_max;
} yolov8n_detection_t;

typedef struct
{
  uint8_t valid;
  uint8_t detection_count;
  uint16_t reserved;
  uint32_t source_frame_counter;
  uint32_t inference_time_ms;
  yolov8n_detection_t detections[YOLOV8N_MAX_DETECTIONS];
} yolov8n_result_t;

/**
  * @brief  Verify the generated network I/O layout and external xSPI2 weights.
  * @return yolov8n_status_t Runtime status.
  */
yolov8n_status_t yolov8n_runtime_init(void);

/**
  * @brief  Crop, quantize, infer, and postprocess one RGB565 visible frame.
  * @param  frame RGB565 source frame.
  * @param  frame_width Source width.
  * @param  frame_height Source height.
  * @param  transform Visible canvas transform shared with the GUI.
  * @param  source_frame_counter Source camera frame counter.
  * @param  result Output detections in the 640x480 GUI canvas coordinates.
  * @return yolov8n_status_t Runtime status.
  */
yolov8n_status_t yolov8n_runtime_run_rgb565(const uint16_t *frame,
                                            uint16_t frame_width,
                                            uint16_t frame_height,
                                            const yolov8n_view_transform_t *transform,
                                            uint32_t source_frame_counter,
                                            yolov8n_result_t *result);

/**
  * @brief  Return the fixed dataset label for one class index.
  * @param  class_id Class index in the model output.
  * @return const char* ASCII label, or "unknown".
  */
const char *yolov8n_runtime_class_name(uint8_t class_id);

#ifdef __cplusplus
}
#endif

#endif /* YOLOV8N_RUNTIME_H */
