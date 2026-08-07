/**
  ******************************************************************************
  * @file    yolov8n_runtime.c
  * @brief   Visible-light YOLOv8n runtime for STM32N6 Neural-ART.
  ******************************************************************************
  * @note
  * This module follows the ST official STM32N6 flow:
  * LL_ATON buffer discovery, LL_ATON_RT_Main(), int8 dequantization,
  * confidence filtering, and class-wise NMS.
  ******************************************************************************
  */

#include "yolov8n_runtime.h"

#include <stddef.h>
#include <string.h>

#ifndef TX_HAS_PARALLEL_NETWORKS
#define TX_HAS_PARALLEL_NETWORKS 0
#endif

#include "ll_aton_NN_interface.h"
#include "ll_aton_runtime.h"
#include "stm32n6xx_hal.h"

#define YOLOV8N_OUTPUT_CHANNELS             (4U + YOLOV8N_CLASS_COUNT)
#define YOLOV8N_INPUT_BYTES                 (YOLOV8N_INPUT_WIDTH * YOLOV8N_INPUT_HEIGHT * 3U)
#define YOLOV8N_OUTPUT_BYTES                (YOLOV8N_OUTPUT_CHANNELS * YOLOV8N_TOTAL_BOXES)
#define YOLOV8N_CANDIDATE_LIMIT             256U
#define YOLOV8N_CONFIDENCE_THRESHOLD        0.25f
#define YOLOV8N_NMS_IOU_THRESHOLD           0.45f
#define YOLOV8N_WEIGHT_ADDRESS              ((uintptr_t)0x71000000UL)
#define YOLOV8N_WEIGHT_BYTE0                0xEBU
#define YOLOV8N_WEIGHT_BYTE1                0xFFU
#define YOLOV8N_WEIGHT_BYTE2                0x00U
#define YOLOV8N_WEIGHT_BYTE3                0xEFU
#define YOLOV8N_LETTERBOX_CONTENT_WIDTH     YOLOV8N_INPUT_WIDTH
#define YOLOV8N_LETTERBOX_CONTENT_HEIGHT    \
  ((YOLOV8N_INPUT_WIDTH * YOLOV8N_CANVAS_HEIGHT) / YOLOV8N_CANVAS_WIDTH)
#define YOLOV8N_LETTERBOX_PAD_TOP           \
  ((YOLOV8N_INPUT_HEIGHT - YOLOV8N_LETTERBOX_CONTENT_HEIGHT) / 2U)
#define YOLOV8N_LETTERBOX_PAD_BOTTOM        \
  (YOLOV8N_INPUT_HEIGHT - YOLOV8N_LETTERBOX_CONTENT_HEIGHT - YOLOV8N_LETTERBOX_PAD_TOP)
#define YOLOV8N_LETTERBOX_RGB8              114
#define YOLOV8N_LETTERBOX_INT8              ((int8_t)(YOLOV8N_LETTERBOX_RGB8 - 128))

typedef struct
{
  float x_center;
  float y_center;
  float width;
  float height;
  float confidence;
  uint8_t class_id;
  uint8_t suppressed;
} yolov8n_candidate_t;

static const char *const s_yolov8n_class_names[YOLOV8N_CLASS_COUNT] =
{
  "capacitor",
  "resistor",
  "ic",
  "connector",
  "diode",
  "transistor",
  "led",
  "inductor",
  "switch"
};

static yolov8n_candidate_t s_yolov8n_candidates[YOLOV8N_CANDIDATE_LIMIT];
static int16_t s_yolov8n_x_map[YOLOV8N_INPUT_WIDTH];
static int16_t s_yolov8n_y_map[YOLOV8N_INPUT_HEIGHT];
static yolov8n_view_transform_t s_yolov8n_map_transform;
static uint16_t s_yolov8n_map_frame_width;
static uint16_t s_yolov8n_map_frame_height;
static int8_t *s_yolov8n_input;
static int8_t *s_yolov8n_output;
static float s_yolov8n_output_scale;
static int16_t s_yolov8n_output_zero_point;
static uint8_t s_yolov8n_maps_valid;
static uint8_t s_yolov8n_initialized;

LL_ATON_DECLARE_NAMED_NN_INSTANCE_AND_INTERFACE(yolov8n);

static float yolov8n_clampf(float value, float minimum, float maximum)
{
  if (value < minimum)
  {
    return minimum;
  }
  if (value > maximum)
  {
    return maximum;
  }
  return value;
}

static float yolov8n_candidate_iou(const yolov8n_candidate_t *a,
                                   const yolov8n_candidate_t *b)
{
  float a_x_min = a->x_center - (a->width * 0.5f);
  float a_y_min = a->y_center - (a->height * 0.5f);
  float a_x_max = a->x_center + (a->width * 0.5f);
  float a_y_max = a->y_center + (a->height * 0.5f);
  float b_x_min = b->x_center - (b->width * 0.5f);
  float b_y_min = b->y_center - (b->height * 0.5f);
  float b_x_max = b->x_center + (b->width * 0.5f);
  float b_y_max = b->y_center + (b->height * 0.5f);
  float intersection_width =
      yolov8n_clampf(((a_x_max < b_x_max) ? a_x_max : b_x_max) -
                     ((a_x_min > b_x_min) ? a_x_min : b_x_min),
                     0.0f,
                     1.0f);
  float intersection_height =
      yolov8n_clampf(((a_y_max < b_y_max) ? a_y_max : b_y_max) -
                     ((a_y_min > b_y_min) ? a_y_min : b_y_min),
                     0.0f,
                     1.0f);
  float intersection = intersection_width * intersection_height;
  float union_area = (a->width * a->height) + (b->width * b->height) - intersection;

  return (union_area > 0.0f) ? (intersection / union_area) : 0.0f;
}

static void yolov8n_sort_candidates(yolov8n_candidate_t *candidate_array,
                                    uint32_t candidate_count)
{
  uint32_t index;

  for (index = 1U; index < candidate_count; index++)
  {
    yolov8n_candidate_t current = candidate_array[index];
    uint32_t insert_index = index;

    while ((insert_index > 0U) &&
           (candidate_array[insert_index - 1U].confidence < current.confidence))
    {
      candidate_array[insert_index] = candidate_array[insert_index - 1U];
      insert_index--;
    }
    candidate_array[insert_index] = current;
  }
}

static uint8_t yolov8n_weights_present(void)
{
  const volatile uint8_t *weight = (const volatile uint8_t *)YOLOV8N_WEIGHT_ADDRESS;

  return ((weight[0] == YOLOV8N_WEIGHT_BYTE0) &&
          (weight[1] == YOLOV8N_WEIGHT_BYTE1) &&
          (weight[2] == YOLOV8N_WEIGHT_BYTE2) &&
          (weight[3] == YOLOV8N_WEIGHT_BYTE3)) ? 1U : 0U;
}

static void yolov8n_build_source_maps(uint16_t frame_width,
                                      uint16_t frame_height,
                                      const yolov8n_view_transform_t *transform)
{
  uint32_t index;
  uint16_t scale_permille =
      (transform->scale_permille != 0U) ? transform->scale_permille : 1000U;

  for (index = 0U; index < YOLOV8N_INPUT_WIDTH; index++)
  {
    int32_t canvas_x =
        (int32_t)((index * YOLOV8N_CANVAS_WIDTH) / YOLOV8N_LETTERBOX_CONTENT_WIDTH);
    int32_t aligned_x =
        ((canvas_x - transform->offset_x - (int32_t)(YOLOV8N_CANVAS_WIDTH / 2U)) * 1000) /
        (int32_t)scale_permille;
    int32_t common_coord;
    int32_t source_coord;

    if (transform->flip_horizontal != 0U)
    {
      aligned_x = -aligned_x;
    }

    if ((transform->rotation_quadrants & 0x01U) == 0U)
    {
      common_coord = (int32_t)(YOLOV8N_CANVAS_WIDTH / 2U) +
                     ((transform->rotation_quadrants == 0U) ? aligned_x : -aligned_x);
      source_coord = (common_coord * (int32_t)frame_width) /
                     (int32_t)YOLOV8N_CANVAS_WIDTH;
      s_yolov8n_x_map[index] =
          ((source_coord >= 0) && (source_coord < (int32_t)frame_width)) ?
          (int16_t)source_coord : (int16_t)-1;
    }
    else
    {
      common_coord = (int32_t)(YOLOV8N_CANVAS_HEIGHT / 2U) +
                     ((transform->rotation_quadrants == 1U) ? -aligned_x : aligned_x);
      source_coord = (common_coord * (int32_t)frame_height) /
                     (int32_t)YOLOV8N_CANVAS_HEIGHT;
      s_yolov8n_x_map[index] =
          ((source_coord >= 0) && (source_coord < (int32_t)frame_height)) ?
          (int16_t)source_coord : (int16_t)-1;
    }
  }

  for (index = 0U; index < YOLOV8N_INPUT_HEIGHT; index++)
  {
    if ((index < YOLOV8N_LETTERBOX_PAD_TOP) ||
        (index >= (YOLOV8N_INPUT_HEIGHT - YOLOV8N_LETTERBOX_PAD_BOTTOM)))
    {
      s_yolov8n_y_map[index] = -1;
      continue;
    }

    int32_t canvas_y =
        (int32_t)(((index - YOLOV8N_LETTERBOX_PAD_TOP) * YOLOV8N_CANVAS_HEIGHT) /
                  YOLOV8N_LETTERBOX_CONTENT_HEIGHT);
    int32_t aligned_y =
        ((canvas_y - transform->offset_y - (int32_t)(YOLOV8N_CANVAS_HEIGHT / 2U)) * 1000) /
        (int32_t)scale_permille;
    int32_t common_coord;
    int32_t source_coord;

    if (transform->flip_vertical != 0U)
    {
      aligned_y = -aligned_y;
    }

    if ((transform->rotation_quadrants & 0x01U) == 0U)
    {
      common_coord = (int32_t)(YOLOV8N_CANVAS_HEIGHT / 2U) +
                     ((transform->rotation_quadrants == 0U) ? aligned_y : -aligned_y);
      source_coord = (common_coord * (int32_t)frame_height) /
                     (int32_t)YOLOV8N_CANVAS_HEIGHT;
      s_yolov8n_y_map[index] =
          ((source_coord >= 0) && (source_coord < (int32_t)frame_height)) ?
          (int16_t)source_coord : (int16_t)-1;
    }
    else
    {
      common_coord = (int32_t)(YOLOV8N_CANVAS_WIDTH / 2U) +
                     ((transform->rotation_quadrants == 1U) ? aligned_y : -aligned_y);
      source_coord = (common_coord * (int32_t)frame_width) /
                     (int32_t)YOLOV8N_CANVAS_WIDTH;
      s_yolov8n_y_map[index] =
          ((source_coord >= 0) && (source_coord < (int32_t)frame_width)) ?
          (int16_t)source_coord : (int16_t)-1;
    }
  }
}

static uint8_t yolov8n_source_maps_match(uint16_t frame_width,
                                         uint16_t frame_height,
                                         const yolov8n_view_transform_t *transform)
{
  return ((s_yolov8n_maps_valid != 0U) &&
          (s_yolov8n_map_frame_width == frame_width) &&
          (s_yolov8n_map_frame_height == frame_height) &&
          (s_yolov8n_map_transform.offset_x == transform->offset_x) &&
          (s_yolov8n_map_transform.offset_y == transform->offset_y) &&
          (s_yolov8n_map_transform.scale_permille == transform->scale_permille) &&
          (s_yolov8n_map_transform.rotation_quadrants == transform->rotation_quadrants) &&
          (s_yolov8n_map_transform.flip_horizontal == transform->flip_horizontal) &&
          (s_yolov8n_map_transform.flip_vertical == transform->flip_vertical)) ? 1U : 0U;
}

static void yolov8n_ensure_source_maps(uint16_t frame_width,
                                       uint16_t frame_height,
                                       const yolov8n_view_transform_t *transform)
{
  if (yolov8n_source_maps_match(frame_width, frame_height, transform) != 0U)
  {
    return;
  }

  yolov8n_build_source_maps(frame_width, frame_height, transform);
  s_yolov8n_map_transform = *transform;
  s_yolov8n_map_frame_width = frame_width;
  s_yolov8n_map_frame_height = frame_height;
  s_yolov8n_maps_valid = 1U;
}

static inline void yolov8n_store_rgb565_input(uint32_t output_index, uint16_t pixel)
{
  uint8_t red5 = (uint8_t)((pixel >> 11U) & 0x1FU);
  uint8_t green6 = (uint8_t)((pixel >> 5U) & 0x3FU);
  uint8_t blue5 = (uint8_t)(pixel & 0x1FU);
  uint8_t red8 = (uint8_t)((red5 << 3U) | (red5 >> 2U));
  uint8_t green8 = (uint8_t)((green6 << 2U) | (green6 >> 4U));
  uint8_t blue8 = (uint8_t)((blue5 << 3U) | (blue5 >> 2U));

  /* Input scale is 1/255 with zero point -128: q = RGB8 - 128. */
  s_yolov8n_input[output_index + 0U] = (int8_t)((int16_t)red8 - 128);
  s_yolov8n_input[output_index + 1U] = (int8_t)((int16_t)green8 - 128);
  s_yolov8n_input[output_index + 2U] = (int8_t)((int16_t)blue8 - 128);
}

static void __attribute__((optimize("O3")))
yolov8n_prepare_input(const uint16_t *frame,
                      uint16_t frame_width,
                      const yolov8n_view_transform_t *transform)
{
  uint32_t x;
  uint32_t y;

  /*
   * Fill letterbox/invalid samples once, then touch only the 320x240 content
   * rows.  The previous loop spent one quarter of its iterations repeatedly
   * writing the same padding value and tested rotation for every pixel.
   */
  memset(s_yolov8n_input, (uint8_t)YOLOV8N_LETTERBOX_INT8, YOLOV8N_INPUT_BYTES);

  if ((transform->rotation_quadrants & 0x01U) == 0U)
  {
    for (y = YOLOV8N_LETTERBOX_PAD_TOP;
         y < (YOLOV8N_INPUT_HEIGHT - YOLOV8N_LETTERBOX_PAD_BOTTOM);
         y++)
    {
      int32_t source_y = s_yolov8n_y_map[y];
      uint32_t output_index = (y * YOLOV8N_INPUT_WIDTH) * 3U;

      if (source_y < 0)
      {
        continue;
      }

      for (x = 0U; x < YOLOV8N_INPUT_WIDTH; x++, output_index += 3U)
      {
        int32_t source_x = s_yolov8n_x_map[x];

        if (source_x >= 0)
        {
          uint16_t pixel =
              frame[((uint32_t)source_y * frame_width) + (uint32_t)source_x];
          yolov8n_store_rgb565_input(output_index, pixel);
        }
      }
    }
  }
  else
  {
    for (y = YOLOV8N_LETTERBOX_PAD_TOP;
         y < (YOLOV8N_INPUT_HEIGHT - YOLOV8N_LETTERBOX_PAD_BOTTOM);
         y++)
    {
      int32_t source_x = s_yolov8n_y_map[y];
      uint32_t output_index = (y * YOLOV8N_INPUT_WIDTH) * 3U;

      if (source_x < 0)
      {
        continue;
      }

      for (x = 0U; x < YOLOV8N_INPUT_WIDTH; x++, output_index += 3U)
      {
        int32_t source_y = s_yolov8n_x_map[x];

        if (source_y >= 0)
        {
          uint16_t pixel =
              frame[((uint32_t)source_y * frame_width) + (uint32_t)source_x];
          yolov8n_store_rgb565_input(output_index, pixel);
        }
      }
    }
  }
}

static uint32_t yolov8n_collect_candidates(void)
{
  uint32_t box_index;
  uint32_t candidate_count = 0U;

  for (box_index = 0U; box_index < YOLOV8N_TOTAL_BOXES; box_index++)
  {
    uint32_t class_index;
    uint8_t best_class = 0U;
    int8_t best_score_q = s_yolov8n_output[(4U * YOLOV8N_TOTAL_BOXES) + box_index];
    float confidence;

    for (class_index = 1U; class_index < YOLOV8N_CLASS_COUNT; class_index++)
    {
      int8_t score_q =
          s_yolov8n_output[((4U + class_index) * YOLOV8N_TOTAL_BOXES) + box_index];

      if (score_q > best_score_q)
      {
        best_score_q = score_q;
        best_class = (uint8_t)class_index;
      }
    }

    confidence =
        ((float)((int16_t)best_score_q - s_yolov8n_output_zero_point)) *
        s_yolov8n_output_scale;
    if ((confidence >= YOLOV8N_CONFIDENCE_THRESHOLD) &&
        (candidate_count < YOLOV8N_CANDIDATE_LIMIT))
    {
      yolov8n_candidate_t *candidate = &s_yolov8n_candidates[candidate_count++];

      candidate->x_center =
          ((float)((int16_t)s_yolov8n_output[(0U * YOLOV8N_TOTAL_BOXES) + box_index] -
                   s_yolov8n_output_zero_point)) * s_yolov8n_output_scale;
      candidate->y_center =
          ((float)((int16_t)s_yolov8n_output[(1U * YOLOV8N_TOTAL_BOXES) + box_index] -
                   s_yolov8n_output_zero_point)) * s_yolov8n_output_scale;
      candidate->width =
          ((float)((int16_t)s_yolov8n_output[(2U * YOLOV8N_TOTAL_BOXES) + box_index] -
                   s_yolov8n_output_zero_point)) * s_yolov8n_output_scale;
      candidate->height =
          ((float)((int16_t)s_yolov8n_output[(3U * YOLOV8N_TOTAL_BOXES) + box_index] -
                   s_yolov8n_output_zero_point)) * s_yolov8n_output_scale;
      candidate->confidence = confidence;
      candidate->class_id = best_class;
      candidate->suppressed = 0U;
    }
  }

  return candidate_count;
}

static void yolov8n_postprocess(uint32_t source_frame_counter,
                                uint32_t inference_time_ms,
                                yolov8n_result_t *result)
{
  uint32_t candidate_count = yolov8n_collect_candidates();
  uint32_t index;

  yolov8n_sort_candidates(s_yolov8n_candidates, candidate_count);
  memset(result, 0, sizeof(*result));
  result->valid = 1U;
  result->source_frame_counter = source_frame_counter;
  result->inference_time_ms = inference_time_ms;

  for (index = 0U;
       (index < candidate_count) && (result->detection_count < YOLOV8N_MAX_DETECTIONS);
       index++)
  {
    yolov8n_candidate_t *candidate = &s_yolov8n_candidates[index];
    uint32_t compare_index;
    float x_min;
    float y_min;
    float x_max;
    float y_max;
    float canvas_y_min;
    float canvas_y_max;
    yolov8n_detection_t *detection;

    if (candidate->suppressed != 0U)
    {
      continue;
    }

    for (compare_index = index + 1U; compare_index < candidate_count; compare_index++)
    {
      yolov8n_candidate_t *other = &s_yolov8n_candidates[compare_index];

      if ((other->suppressed == 0U) &&
          (other->class_id == candidate->class_id) &&
          (yolov8n_candidate_iou(candidate, other) > YOLOV8N_NMS_IOU_THRESHOLD))
      {
        other->suppressed = 1U;
      }
    }

    x_min = yolov8n_clampf(candidate->x_center - (candidate->width * 0.5f), 0.0f, 1.0f);
    y_min = yolov8n_clampf(candidate->y_center - (candidate->height * 0.5f), 0.0f, 1.0f);
    x_max = yolov8n_clampf(candidate->x_center + (candidate->width * 0.5f), 0.0f, 1.0f);
    y_max = yolov8n_clampf(candidate->y_center + (candidate->height * 0.5f), 0.0f, 1.0f);
    canvas_y_min =
        yolov8n_clampf(((y_min * (float)YOLOV8N_INPUT_HEIGHT) -
                        (float)YOLOV8N_LETTERBOX_PAD_TOP) /
                       (float)YOLOV8N_LETTERBOX_CONTENT_HEIGHT,
                       0.0f,
                       1.0f);
    canvas_y_max =
        yolov8n_clampf(((y_max * (float)YOLOV8N_INPUT_HEIGHT) -
                        (float)YOLOV8N_LETTERBOX_PAD_TOP) /
                       (float)YOLOV8N_LETTERBOX_CONTENT_HEIGHT,
                       0.0f,
                       1.0f);
    if ((x_max <= x_min) || (canvas_y_max <= canvas_y_min))
    {
      continue;
    }

    detection = &result->detections[result->detection_count++];
    detection->valid = 1U;
    detection->class_id = candidate->class_id;
    detection->confidence_permille =
        (uint16_t)yolov8n_clampf((candidate->confidence * 1000.0f) + 0.5f, 0.0f, 1000.0f);
    detection->x_min = (uint16_t)((uint32_t)(x_min * YOLOV8N_CANVAS_WIDTH));
    detection->y_min = (uint16_t)((uint32_t)(canvas_y_min * YOLOV8N_CANVAS_HEIGHT));
    detection->x_max = (uint16_t)((uint32_t)(x_max * YOLOV8N_CANVAS_WIDTH));
    detection->y_max = (uint16_t)((uint32_t)(canvas_y_max * YOLOV8N_CANVAS_HEIGHT));
  }
}

yolov8n_status_t yolov8n_runtime_init(void)
{
  const LL_Buffer_InfoTypeDef *input_info = LL_ATON_Input_Buffers_Info_yolov8n();
  const LL_Buffer_InfoTypeDef *output_info = LL_ATON_Output_Buffers_Info_yolov8n();

  if ((input_info == NULL) || (output_info == NULL) ||
      (input_info[0].name == NULL) || (output_info[0].name == NULL) ||
      (LL_Buffer_len(&input_info[0]) != YOLOV8N_INPUT_BYTES) ||
      (LL_Buffer_len(&output_info[0]) != YOLOV8N_OUTPUT_BYTES) ||
      (output_info[0].scale == NULL) || (output_info[0].offset == NULL))
  {
    return YOLOV8N_STATUS_INVALID_NETWORK_IO;
  }

  if (yolov8n_weights_present() == 0U)
  {
    return YOLOV8N_STATUS_WEIGHTS_MISSING;
  }

  s_yolov8n_input = (int8_t *)LL_Buffer_addr_start(&input_info[0]);
  s_yolov8n_output = (int8_t *)LL_Buffer_addr_start(&output_info[0]);
  s_yolov8n_output_scale = output_info[0].scale[0];
  s_yolov8n_output_zero_point = output_info[0].offset[0];
  s_yolov8n_initialized = 1U;

  return YOLOV8N_STATUS_OK;
}

yolov8n_status_t yolov8n_runtime_run_rgb565(const uint16_t *frame,
                                            uint16_t frame_width,
                                            uint16_t frame_height,
                                            const yolov8n_view_transform_t *transform,
                                            uint32_t source_frame_counter,
                                            yolov8n_result_t *result)
{
  uint32_t inference_start_ms;
  uint32_t inference_time_ms;

  if ((frame == NULL) || (frame_width == 0U) || (frame_height == 0U) ||
      (transform == NULL) || (result == NULL))
  {
    return YOLOV8N_STATUS_INVALID_ARGUMENT;
  }

  if (s_yolov8n_initialized == 0U)
  {
    yolov8n_status_t init_status = yolov8n_runtime_init();

    if (init_status != YOLOV8N_STATUS_OK)
    {
      return init_status;
    }
  }

  yolov8n_ensure_source_maps(frame_width, frame_height, transform);
  yolov8n_prepare_input(frame, frame_width, transform);
  __DMB();

  inference_start_ms = HAL_GetTick();
  LL_ATON_RT_Main(&NN_Instance_yolov8n);
  inference_time_ms = HAL_GetTick() - inference_start_ms;
  __DMB();

  yolov8n_postprocess(source_frame_counter, inference_time_ms, result);
  return YOLOV8N_STATUS_OK;
}

const char *yolov8n_runtime_class_name(uint8_t class_id)
{
  return (class_id < YOLOV8N_CLASS_COUNT) ?
         s_yolov8n_class_names[class_id] :
         "unknown";
}
