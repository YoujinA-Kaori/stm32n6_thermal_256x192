/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    app_threadx.c
  * @author  MCD Application Team
  * @brief   ThreadX applicative file
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "app_threadx.h"
#include "app_camera_resolution.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdarg.h>
#include <string.h>

#include "main.h"
#include "lvgl.h"
#include "lv_port_disp.h"
#include "lv_port_indev.h"
#include "gui_guider.h"
#include "events_init.h"
#include "custom.h"
#include "app_filex.h"
#include "i2c.h"
#include "libirtemp.h"
#include "thermal_project_config.h"
#include "yolov8n_runtime.h"
#include "BQ27441/bq27441g1a.h"
#include "IMX219/Inc/app_camera_imx219.h"
#include "IMX219/Inc/app_camera_isp.h"
#include "Tiny1C/tiny1c_thermal_app.h"
#include "Tiny1C/tiny1c_vdcmd_app.h"
#include "usart.h"
#include "RGBLCD/rgblcd.h"
#include "dcmipp.h"

/* USER CODE END Includes */


/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct __attribute__((packed))
{
  uint16_t sync_word;
  uint16_t packet_type;
  uint32_t frame_counter;
  uint16_t frame_width;
  uint16_t frame_height;
  uint16_t payload_bytes;
  uint16_t center_temp14;
  uint16_t min_temp14;
  uint16_t max_temp14;
} app_threadx_uart_stream_header_t;


/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define CFG_THERMAL_THREAD_STACK_SIZE         4096U
#define CFG_THERMAL_THREAD_PRIORITY           13U
#define CFG_GUI_THREAD_STACK_SIZE             8192U
#define CFG_GUI_THREAD_PRIORITY               10U
#define CFG_UART_STREAM_THREAD_STACK_SIZE     4096U
#define CFG_UART_STREAM_THREAD_PRIORITY       15U
#define CFG_UART_STREAM_SOURCE_WIDTH          CFG_THERMAL_SENSOR_WIDTH
#define CFG_UART_STREAM_SOURCE_HEIGHT         CFG_THERMAL_SENSOR_HEIGHT
#define CFG_UART_STREAM_DOWNSAMPLE_STEP_X     CFG_THERMAL_UART_DOWNSAMPLE_STEP_X
#define CFG_UART_STREAM_DOWNSAMPLE_STEP_Y     CFG_THERMAL_UART_DOWNSAMPLE_STEP_Y
#define CFG_UART_STREAM_FRAME_WIDTH           CFG_THERMAL_UART_FRAME_WIDTH
#define CFG_UART_STREAM_FRAME_HEIGHT          CFG_THERMAL_UART_FRAME_HEIGHT
#define CFG_UART_STREAM_PAYLOAD_BYTES         (CFG_UART_STREAM_FRAME_WIDTH * CFG_UART_STREAM_FRAME_HEIGHT * sizeof(uint16_t))
#define CFG_UART_STREAM_SYNC_WORD             0x55AAU
#define CFG_UART_STREAM_PACKET_TYPE_TEMP14    0x0001U
#define CFG_UART_ENABLE                       1U
#define CFG_UART_STREAM_PERIOD_MS             67U
#define CFG_UART_STREAM_PERIOD_TICKS          (((CFG_UART_STREAM_PERIOD_MS * TX_TIMER_TICKS_PER_SECOND) + 999U) / 1000U)
#define CFG_UART_AI_DRAIN_TIMEOUT_MS           60U
#define CFG_UART_COMMAND_THREAD_STACK_SIZE    4096U
#define CFG_UART_COMMAND_THREAD_PRIORITY      16U
#define CFG_UART_FILE_WEB_TIMEOUT_MS          4000U
#define CFG_UART_COMMAND_LINE_MAX             96U
#define CFG_UART_COMMAND_RX_RING_SIZE          128U
#define CFG_UART_COMMAND_RX_RING_MASK          (CFG_UART_COMMAND_RX_RING_SIZE - 1U)
#define CFG_UART_COMMAND_TX_LINE_MAX          768U
#define CFG_UART_FILE_BASE64_CHUNK_BYTES      384U
#define CFG_UART_FILE_BASE64_CHUNK_TEXT       (((CFG_UART_FILE_BASE64_CHUNK_BYTES + 2U) / 3U) * 4U)
#define CFG_UART_FILE_MAX_LISTED_SNAPSHOTS    32U
#define CFG_UART_FILE_NAME_STRIDE             CFG_APP_FILEX_SNAPSHOT_NAME_LEN
#define CFG_UART_FILE_MAX_WIDTH               640U
#define CFG_UART_FILE_MAX_HEIGHT              480U
#define CFG_UART_FILE_MAX_PIXELS              (CFG_UART_FILE_MAX_WIDTH * CFG_UART_FILE_MAX_HEIGHT)
#define CFG_UART_FILE_WEB_TIMEOUT_TICKS       (((CFG_UART_FILE_WEB_TIMEOUT_MS * TX_TIMER_TICKS_PER_SECOND) + 999U) / 1000U)
#define CFG_LIBIRTEMP_TEST_EMISSIVITY         0.95F
#define CFG_LIBIRTEMP_TEST_TAU_Q14            16384U
#define CFG_LIBIRTEMP_TEST_AMBIENT_TEMP_C     25.0F
#define CFG_GUI_PREVIEW_WIDTH                 432U
#define CFG_GUI_PREVIEW_HEIGHT                324U
#define CFG_GUI_FULLSCREEN_WIDTH              640U
#define CFG_GUI_FULLSCREEN_HEIGHT             480U
#define CFG_CAMERA_CANVAS_WIDTH               640U
#define CFG_CAMERA_CANVAS_HEIGHT              480U
#define CFG_CAMERA_ALIGNMENT_SCALE_MIN        500U
#define CFG_CAMERA_ALIGNMENT_SCALE_MAX        2000U
#define CFG_CAMERA_ALIGNMENT_OFFSET_MIN_X     (-256)
#define CFG_CAMERA_ALIGNMENT_OFFSET_MAX_X     256
#define CFG_CAMERA_ALIGNMENT_OFFSET_MIN_Y     (-192)
#define CFG_CAMERA_ALIGNMENT_OFFSET_MAX_Y     192
#define CFG_CAMERA_ALIGNMENT_DEFAULT_OFFSET_X 29
#define CFG_CAMERA_ALIGNMENT_DEFAULT_OFFSET_Y (-7)
#define CFG_CAMERA_ALIGNMENT_DEFAULT_SCALE    640U
#define CFG_CAMERA_ALIGNMENT_DEFAULT_ALPHA    128U
#define CFG_CAMERA_ALIGNMENT_DEFAULT_ROTATION 3U
#define CFG_CAMERA_ALIGNMENT_DEFAULT_FLIP_HORIZONTAL 0U
#define CFG_CAMERA_ALIGNMENT_DEFAULT_FLIP_VERTICAL   0U
#define CFG_GUI_OVERLAY_UPDATE_PERIOD_MS      125U
#define CFG_EXTREMA_UPDATE_THREAD_STACK_SIZE  2048U
#define CFG_EXTREMA_UPDATE_THREAD_PRIORITY    18U
#define CFG_EXTREMA_UPDATE_PERIOD_MS          125U
#define CFG_EXTREMA_UPDATE_PERIOD_TICKS       (((CFG_EXTREMA_UPDATE_PERIOD_MS * TX_TIMER_TICKS_PER_SECOND) + 999U) / 1000U)
#define CFG_BATTERY_THREAD_STACK_SIZE         2048U
#define CFG_BATTERY_THREAD_PRIORITY           19U
#define CFG_BATTERY_POLL_PERIOD_MS            1000U
#define CFG_BATTERY_POLL_PERIOD_TICKS         (((CFG_BATTERY_POLL_PERIOD_MS * TX_TIMER_TICKS_PER_SECOND) + 999U) / 1000U)
#define CFG_BATTERY_I2C_TIMEOUT_MS            100U
#define CFG_IMX219_THREAD_STACK_SIZE           3072U
#define CFG_IMX219_THREAD_PRIORITY             20U
#define CFG_IMX219_STARTUP_DELAY_MS            2000U
#define CFG_IMX219_RETRY_DELAY_MS              2000U
#define CFG_IMX219_CONTROL_PERIOD_MS           250U
#define CFG_IMX219_PHY_FALLBACK_DELAY_MS       1000U
#define CFG_IMX219_SENSOR_WIDTH                APP_IMX219_SENSOR_WIDTH
#define CFG_IMX219_SENSOR_HEIGHT               APP_IMX219_SENSOR_HEIGHT
#define CFG_IMX219_FRAME_WIDTH                 APP_IMX219_FRAME_WIDTH
#define CFG_IMX219_FRAME_HEIGHT                APP_IMX219_FRAME_HEIGHT
#define CFG_IMX219_FRAME_BYTES                 (CFG_IMX219_FRAME_WIDTH * CFG_IMX219_FRAME_HEIGHT * sizeof(uint16_t))
#define CFG_FUSION_THREAD_STACK_SIZE           3072U
#define CFG_FUSION_THREAD_PRIORITY             14U
#define CFG_YOLOV8N_THREAD_STACK_SIZE           4096U
/*
 * LL_ATON async execution wakes this thread between hundreds of NPU epochs.
 * Keep it above thermal/fusion workers so the next epoch is submitted without
 * scheduler-sized gaps.  Priority 9 places inference just above the GUI
 * thread (priority 10); hardware epochs still block on the ATON semaphore,
 * so the GUI can run while Neural-ART is executing.
 */
#define CFG_YOLOV8N_THREAD_PRIORITY             9U
/*
 * Minimum inference start-to-start interval.  The camera runs at 15 fps, so
 * 50 ms removes the old post-inference 250 ms dead time without allowing a
 * failed/fast inference path to spin continuously.
 */
#define CFG_YOLOV8N_MIN_INTERVAL_MS             50U
#define CFG_FUSION_NATIVE_WIDTH                CFG_THERMAL_SENSOR_WIDTH
#define CFG_FUSION_NATIVE_HEIGHT               CFG_THERMAL_SENSOR_HEIGHT
#define CFG_FUSION_NATIVE_PIXELS               (CFG_FUSION_NATIVE_WIDTH * CFG_FUSION_NATIVE_HEIGHT)
#define CFG_FUSION_HOT_MIN_RISE_TEMP14         64U
#define CFG_FUSION_HOT_TOP_RANGE_DIVISOR       3U
#define CFG_FUSION_HOT_NEIGHBOUR_MIN           3U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
static TX_THREAD g_thermal_thread;
static TX_THREAD g_gui_thread;
static TX_THREAD g_uart_stream_thread;
static TX_THREAD g_uart_command_thread;
static TX_THREAD g_extrema_update_thread;
static TX_THREAD g_battery_thread;
static TX_THREAD g_imx219_thread;
static TX_THREAD g_fusion_thread;
static TX_THREAD g_yolov8n_thread;
static TX_MUTEX g_yolov8n_mutex;
static TX_MUTEX g_uart_ai_schedule_mutex;
static ULONG g_thermal_thread_stack[CFG_THERMAL_THREAD_STACK_SIZE / sizeof(ULONG)];
static ULONG g_gui_thread_stack[CFG_GUI_THREAD_STACK_SIZE / sizeof(ULONG)];
static ULONG g_uart_stream_thread_stack[CFG_UART_STREAM_THREAD_STACK_SIZE / sizeof(ULONG)];
static ULONG g_uart_command_thread_stack[CFG_UART_COMMAND_THREAD_STACK_SIZE / sizeof(ULONG)];
static ULONG g_extrema_update_thread_stack[CFG_EXTREMA_UPDATE_THREAD_STACK_SIZE / sizeof(ULONG)];
static ULONG g_battery_thread_stack[CFG_BATTERY_THREAD_STACK_SIZE / sizeof(ULONG)];
static ULONG g_imx219_thread_stack[CFG_IMX219_THREAD_STACK_SIZE / sizeof(ULONG)];
static ULONG g_fusion_thread_stack[CFG_FUSION_THREAD_STACK_SIZE / sizeof(ULONG)];
static ULONG g_yolov8n_thread_stack[CFG_YOLOV8N_THREAD_STACK_SIZE / sizeof(ULONG)];
static uint16_t g_imx219_rgb565_frame_a[CFG_IMX219_FRAME_WIDTH * CFG_IMX219_FRAME_HEIGHT]
  __attribute__((section(".EXTRAM"), aligned(32)));
static uint16_t g_imx219_rgb565_frame_b[CFG_IMX219_FRAME_WIDTH * CFG_IMX219_FRAME_HEIGHT]
  __attribute__((section(".EXTRAM"), aligned(32)));
volatile int32_t g_imx219_runtime_status = APP_CAMERA_IMX219_ERROR_I2C;
volatile uint16_t g_imx219_runtime_chip_id = 0U;
volatile uint32_t g_imx219_runtime_frame_counter = 0U;
volatile uint32_t g_imx219_last_frame_timestamp_ms = 0U;
volatile uint32_t g_imx219_recovery_count = 0U;
volatile uint32_t g_imx219_error_count = 0U;
volatile uint32_t g_imx219_no_frame_count = 0U;
volatile uint32_t g_imx219_dcmipp_error_count = 0U;
volatile uint32_t g_imx219_csi_line_error_count = 0U;
volatile uint32_t g_imx219_last_dcmipp_error = 0U;
volatile uint32_t g_imx219_last_csi_error_lane = 0U;
volatile uint32_t g_imx219_csi_error_lane_mask = 0U;
volatile uint32_t g_imx219_last_csi_error_code = 0U;
volatile uint32_t g_imx219_last_csi_sr1 = 0U;
volatile uint32_t g_imx219_csi_sr1_current = 0U;
volatile uint16_t g_imx219_phy_bitrate_mbps = 450U;
static volatile uintptr_t g_imx219_completed_frame_address = 0U;
static volatile uint8_t g_imx219_recovery_requested = 0U;
static volatile int32_t g_imx219_recovery_reason = APP_CAMERA_IMX219_ERROR_DCMIPP;
static volatile app_camera_view_mode_t g_camera_view_mode = APP_CAMERA_VIEW_THERMAL;
static volatile app_camera_alignment_t g_camera_alignment =
{
  .offset_x = CFG_CAMERA_ALIGNMENT_DEFAULT_OFFSET_X,
  .offset_y = CFG_CAMERA_ALIGNMENT_DEFAULT_OFFSET_Y,
  .scale_permille = CFG_CAMERA_ALIGNMENT_DEFAULT_SCALE,
  .visible_alpha = CFG_CAMERA_ALIGNMENT_DEFAULT_ALPHA,
  .rotation_quadrants = CFG_CAMERA_ALIGNMENT_DEFAULT_ROTATION,
  .flip_horizontal = CFG_CAMERA_ALIGNMENT_DEFAULT_FLIP_HORIZONTAL,
  .flip_vertical = CFG_CAMERA_ALIGNMENT_DEFAULT_FLIP_VERTICAL,
};
static volatile uint32_t g_camera_render_generation = 1U;
static uint16_t g_fusion_rgb565_frame_a[CFG_FUSION_NATIVE_PIXELS]
  __attribute__((section(".EXTRAM"), aligned(32)));
static uint16_t g_fusion_rgb565_frame_b[CFG_FUSION_NATIVE_PIXELS]
  __attribute__((section(".EXTRAM"), aligned(32)));
static int16_t g_fusion_visible_x_map[CFG_FUSION_NATIVE_WIDTH];
static int16_t g_fusion_visible_y_map[CFG_FUSION_NATIVE_HEIGHT];
static volatile uintptr_t g_fusion_completed_frame_address = 0U;
static volatile uint32_t g_fusion_frame_counter = 0U;
static yolov8n_result_t g_yolov8n_result;
static volatile int32_t g_yolov8n_status = YOLOV8N_STATUS_INVALID_NETWORK_IO;
static volatile uint8_t g_yolov8n_model_ready = 0U;
static uint16_t g_yolov8n_npu_clock_mhz = 0U;
static uint16_t g_yolov8n_npuram_clock_mhz = 0U;
static volatile uint8_t g_yolov8n_inference_active = 0U;
static volatile float g_libirtemp_probe_sink_c = 0.0f;
static volatile uint8_t g_uart_stream_tx_busy = 0U;
static volatile uint32_t g_uart_stream_start_count = 0U;
static volatile uint32_t g_uart_stream_complete_count = 0U;
static volatile uint32_t g_uart_stream_error_count = 0U;
static volatile uint32_t g_uart_file_hold_mask = 0U;
static volatile ULONG g_uart_web_file_hold_expire_tick = 0U;
static volatile uint8_t g_tiny1c_app_started = 0U;
static volatile int32_t g_tiny1c_start_status = (int32_t)IR_SUCCESS;
static volatile uint8_t g_extrema_cache_valid = 0U;
static volatile uint16_t g_extrema_cache_min_temp14 = 0U;
static volatile uint16_t g_extrema_cache_max_temp14 = 0U;
static volatile uint16_t g_extrema_cache_min_temp_x = 0U;
static volatile uint16_t g_extrema_cache_min_temp_y = 0U;
static volatile uint16_t g_extrema_cache_max_temp_x = 0U;
static volatile uint16_t g_extrema_cache_max_temp_y = 0U;
static volatile uint8_t g_battery_cache_valid = 0U;
static volatile uint8_t g_battery_cache_percent = 0U;
static volatile uint8_t g_battery_cache_charge_state = (uint8_t)BQ27441_CHARGE_STATUS_SLEEP;
static BQ27441_Device_t g_battery_device;
static uint8_t g_uart_stream_tx_buffer[sizeof(app_threadx_uart_stream_header_t) + CFG_UART_STREAM_PAYLOAD_BYTES]
  __attribute__((aligned(32)));
static uint8_t g_uart_command_rx_line[CFG_UART_COMMAND_LINE_MAX];
static uint8_t g_uart_command_rx_ring[CFG_UART_COMMAND_RX_RING_SIZE];
static uint8_t g_uart_command_rx_irq_byte;
static volatile uint16_t g_uart_command_rx_head = 0U;
static volatile uint16_t g_uart_command_rx_tail = 0U;
static uint8_t g_uart_command_tx_line[CFG_UART_COMMAND_TX_LINE_MAX];
static uint8_t g_uart_file_chunk_base64[CFG_UART_FILE_BASE64_CHUNK_TEXT + 4U];
static CHAR g_uart_file_snapshot_names[CFG_UART_FILE_MAX_LISTED_SNAPSHOTS][CFG_UART_FILE_NAME_STRIDE];
static lv_img_dsc_t g_gui_preview_img_dsc;
static lv_img_dsc_t g_gui_fullscreen_img_dsc;
static uint16_t g_gui_preview_rgb565_frame[CFG_GUI_PREVIEW_WIDTH * CFG_GUI_PREVIEW_HEIGHT]
  __attribute__((section(".EXTRAM"), aligned(32)));
static uint16_t g_gui_fullscreen_rgb565_frame[CFG_GUI_FULLSCREEN_WIDTH * CFG_GUI_FULLSCREEN_HEIGHT]
  __attribute__((section(".EXTRAM"), aligned(32)));
static uint16_t g_gui_camera_canvas_rgb565[CFG_CAMERA_CANVAS_WIDTH * CFG_CAMERA_CANVAS_HEIGHT]
  __attribute__((section(".EXTRAM"), aligned(32)));
static int16_t g_gui_visible_x_map[CFG_CAMERA_CANVAS_WIDTH];
static int16_t g_gui_visible_y_map[CFG_CAMERA_CANVAS_HEIGHT];
static uint16_t g_uart_file_rgb565_frame[CFG_UART_FILE_MAX_PIXELS]
  __attribute__((section(".EXTRAM"), aligned(32)));
static volatile uint8_t g_yolov8n_runtime_enable = 0U;
static volatile uint32_t g_yolov8n_iac_fault_count = 0U;
static volatile uint32_t g_yolov8n_iac_last_periph_id = 0U;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */
static VOID app_threadx_thermal_thread_entry(ULONG thread_input);
static VOID app_threadx_gui_thread_entry(ULONG thread_input);
static VOID app_threadx_uart_stream_thread_entry(ULONG thread_input);
static VOID app_threadx_uart_command_thread_entry(ULONG thread_input);
static VOID app_threadx_extrema_update_thread_entry(ULONG thread_input);
static VOID app_threadx_battery_thread_entry(ULONG thread_input);
static VOID app_threadx_imx219_thread_entry(ULONG thread_input);
static VOID app_threadx_fusion_thread_entry(ULONG thread_input);
static VOID app_threadx_yolov8n_thread_entry(ULONG thread_input);
static void app_threadx_uart_process_command_line(const uint8_t *command_line_ptr);
static uint8_t app_threadx_uart_command_rx_pop(uint8_t *rx_byte_ptr);
static UINT app_threadx_uart_send_text(const char *text_ptr);
static UINT app_threadx_uart_send_text_fmt(const char *format_ptr, ...);
static void app_threadx_uart_wait_for_tx_idle(void);
static uint8_t app_threadx_uart_file_mode_active_internal(void);
static void app_threadx_uart_file_hold_set(uint32_t hold_mask);
static void app_threadx_uart_file_hold_clear(uint32_t hold_mask);
static UINT app_threadx_uart_send_snapshot_list(void);
static UINT app_threadx_uart_send_snapshot_latest(void);
static UINT app_threadx_uart_send_snapshot_named(const CHAR *file_name_ptr);
static uint32_t app_threadx_base64_encode(const uint8_t *input_ptr,
                                          uint32_t input_size,
                                          char *output_ptr,
                                          uint32_t output_capacity);
static uint32_t app_threadx_uart_stream_build_packet(uint8_t *tx_buffer, const uint16_t *temp14_frame, uint32_t frame_counter);
static void app_threadx_uart_stream_clean_dcache(void *buffer_addr, uint32_t buffer_size);
static int32_t app_threadx_temp14_to_centi_celsius(uint16_t temp14_value);
static int32_t app_threadx_temp14_to_compensated_centi_celsius(uint16_t temp14_value);
static int32_t app_threadx_centi_celsius_to_unit_centi_celsius(int32_t temp_centi_c, uint8_t unit_celsius);
static int32_t app_threadx_float_to_centi_celsius(float temp_c);
static uint16_t app_threadx_temp14_get_preview_oriented_sample(const uint16_t *temp14_frame,
                                                               uint16_t frame_width,
                                                               uint16_t frame_height,
                                                               uint16_t preview_x,
                                                               uint16_t preview_y);
static uint16_t __attribute__((unused)) app_threadx_rgb565_average4(uint16_t c00,
                                            uint16_t c10,
                                            uint16_t c01,
                                            uint16_t c11);
static void app_threadx_gui_set_badge_text(lv_obj_t *badge, const char *text);
static uint8_t app_threadx_gui_update_preview(lv_ui *ui);
static void app_threadx_gui_update_fullscreen_image(void);
static void app_threadx_gui_format_battery_text(char *buffer, uint32_t buffer_size);
static void app_threadx_gui_format_ai_status_text(char *buffer, uint32_t buffer_size);
static void app_threadx_gui_update_preview_layer(lv_obj_t *preview_img,
                                                 lv_obj_t *preview_center_temp,
                                                 lv_obj_t *preview_max_temp,
                                                 lv_obj_t *preview_min_temp,
                                                 lv_obj_t *preview_max_marker,
                                                 lv_obj_t *preview_min_marker,
                                                 uint16_t preview_width,
                                                 uint16_t preview_height,
                                                 uint16_t frame_width,
                                                 uint16_t frame_height,
                                                 uint8_t mirror_enable,
                                                 uint8_t flip_enable,
                                                 uint8_t unit_celsius,
                                                 uint16_t min_temp14,
                                                 uint16_t max_temp14,
                                                 int32_t center_temp_centi_c,
                                                 uint16_t min_temp_x,
                                                 uint16_t min_temp_y,
                                                 uint16_t max_temp_x,
                                                 uint16_t max_temp_y);
static void app_threadx_dcache_clean_by_addr(void *buffer_addr, uint32_t buffer_size);
static void app_threadx_dcache_invalidate_by_addr(void *buffer_addr, uint32_t buffer_size);
static uint8_t app_threadx_yolov8n_get_result_snapshot(yolov8n_result_t *result_ptr);
static void app_threadx_gui_draw_yolov8n_boxes_rgb565(uint16_t *frame,
                                                       uint16_t frame_width,
                                                       uint16_t frame_height,
                                                       const yolov8n_result_t *result_ptr);
static void app_threadx_gui_build_scaled_frame(const uint16_t *source_frame,
                                               uint16_t *dest_frame,
                                               uint16_t source_width,
                                               uint16_t source_height,
                                               uint16_t dest_width,
                                               uint16_t dest_height);
static const uint16_t *app_threadx_imx219_get_completed_frame(void);
static const uint16_t *app_threadx_fusion_get_completed_frame(void);
static uint8_t app_threadx_fusion_build_native_frame(uint16_t *dest_frame);
static uint8_t app_threadx_gui_build_camera_canvas(void);
static void app_threadx_gui_render_camera_frame(uint16_t *dest_frame,
                                                uint16_t dest_width,
                                                uint16_t dest_height);
static void app_threadx_gui_format_temp_text(char *buffer, uint32_t buffer_size, const char *prefix, int32_t temp_centi_c, uint8_t unit_celsius);

/* USER CODE END PFP */

/**
  * @brief  Application ThreadX Initialization.
  * @param memory_ptr: memory pointer
  * @retval int
  */
UINT App_ThreadX_Init(VOID *memory_ptr)
{
  UINT ret = TX_SUCCESS;
  /* USER CODE BEGIN App_ThreadX_MEM_POOL */
  TX_PARAMETER_NOT_USED(memory_ptr);

  /* USER CODE END App_ThreadX_MEM_POOL */
  /* USER CODE BEGIN App_ThreadX_Init */
  ret = app_i2c4_bus_mutex_init();
  if (ret != TX_SUCCESS)
  {
    return ret;
  }


  ret = tx_mutex_create(&g_yolov8n_mutex, "yolov8n_mutex", TX_NO_INHERIT);
  if (ret != TX_SUCCESS)
  {
    return ret;
  }

  ret = tx_mutex_create(&g_uart_ai_schedule_mutex, "uart_ai_schedule_mutex", TX_INHERIT);
  if (ret != TX_SUCCESS)
  {
    return ret;
  }


  ret = tx_thread_create(&g_thermal_thread,
                         "thermal_thread",
                         app_threadx_thermal_thread_entry,
                         0U,
                         g_thermal_thread_stack,
                         sizeof(g_thermal_thread_stack),
                         CFG_THERMAL_THREAD_PRIORITY,
                         CFG_THERMAL_THREAD_PRIORITY,
                         TX_NO_TIME_SLICE,
                         TX_AUTO_START);
  if (ret != TX_SUCCESS)
  {
    return ret;
  }

  ret = tx_thread_create(&g_gui_thread,
                         "gui_thread",
                         app_threadx_gui_thread_entry,
                         0U,
                         g_gui_thread_stack,
                         sizeof(g_gui_thread_stack),
                         CFG_GUI_THREAD_PRIORITY,
                         CFG_GUI_THREAD_PRIORITY,
                         TX_NO_TIME_SLICE,
                         TX_AUTO_START);
  if (ret != TX_SUCCESS)
  {
    return ret;
  }

#if (CFG_UART_ENABLE != 0U)
  ret = tx_thread_create(&g_uart_stream_thread,
                         "uart_stream_thread",
                         app_threadx_uart_stream_thread_entry,
                         0U,
                         g_uart_stream_thread_stack,
                         sizeof(g_uart_stream_thread_stack),
                         CFG_UART_STREAM_THREAD_PRIORITY,
                         CFG_UART_STREAM_THREAD_PRIORITY,
                         TX_NO_TIME_SLICE,
                         TX_AUTO_START);
  if (ret != TX_SUCCESS)
  {
    return ret;
  }

  ret = tx_thread_create(&g_uart_command_thread,
                         "uart_command_thread",
                         app_threadx_uart_command_thread_entry,
                         0U,
                         g_uart_command_thread_stack,
                         sizeof(g_uart_command_thread_stack),
                         CFG_UART_COMMAND_THREAD_PRIORITY,
                         CFG_UART_COMMAND_THREAD_PRIORITY,
                         TX_NO_TIME_SLICE,
                         TX_AUTO_START);
  if (ret != TX_SUCCESS)
  {
    return ret;
  }
#endif

  ret = tx_thread_create(&g_extrema_update_thread,
                         "extrema_update_thread",
                         app_threadx_extrema_update_thread_entry,
                         0U,
                         g_extrema_update_thread_stack,
                         sizeof(g_extrema_update_thread_stack),
                         CFG_EXTREMA_UPDATE_THREAD_PRIORITY,
                         CFG_EXTREMA_UPDATE_THREAD_PRIORITY,
                         TX_NO_TIME_SLICE,
                         TX_AUTO_START);
  if (ret != TX_SUCCESS)
  {
    return ret;
  }

  ret = tx_thread_create(&g_battery_thread,
                         "battery_thread",
                         app_threadx_battery_thread_entry,
                         0U,
                         g_battery_thread_stack,
                         sizeof(g_battery_thread_stack),
                         CFG_BATTERY_THREAD_PRIORITY,
                         CFG_BATTERY_THREAD_PRIORITY,
                         TX_NO_TIME_SLICE,
                         TX_AUTO_START);
  if (ret != TX_SUCCESS)
  {
    return ret;
  }

  ret = tx_thread_create(&g_imx219_thread,
                         "imx219_thread",
                         app_threadx_imx219_thread_entry,
                         0U,
                         g_imx219_thread_stack,
                         sizeof(g_imx219_thread_stack),
                         CFG_IMX219_THREAD_PRIORITY,
                         CFG_IMX219_THREAD_PRIORITY,
                         TX_NO_TIME_SLICE,
                         TX_AUTO_START);
  if (ret != TX_SUCCESS)
  {
    return ret;
  }

  ret = tx_thread_create(&g_fusion_thread,
                         "fusion_thread",
                         app_threadx_fusion_thread_entry,
                         0U,
                         g_fusion_thread_stack,
                         sizeof(g_fusion_thread_stack),
                         CFG_FUSION_THREAD_PRIORITY,
                         CFG_FUSION_THREAD_PRIORITY,
                         TX_NO_TIME_SLICE,
                         TX_AUTO_START);
  if (ret != TX_SUCCESS)
  {
    return ret;
  }

  ret = tx_thread_create(&g_yolov8n_thread,
                         "yolov8n_thread",
                         app_threadx_yolov8n_thread_entry,
                         0U,
                         g_yolov8n_thread_stack,
                         sizeof(g_yolov8n_thread_stack),
                         CFG_YOLOV8N_THREAD_PRIORITY,
                         CFG_YOLOV8N_THREAD_PRIORITY,
                         TX_NO_TIME_SLICE,
                         TX_AUTO_START);
  /* USER CODE END App_ThreadX_Init */

  return ret;
}

  /**
  * @brief  Function that implements the kernel's initialization.
  * @param  None
  * @retval None
  */
void MX_ThreadX_Init(void)
{
  /* USER CODE BEGIN Before_Kernel_Start */

  /* USER CODE END Before_Kernel_Start */

  tx_kernel_enter();

  /* USER CODE BEGIN Kernel_Start_Error */

  /* USER CODE END Kernel_Start_Error */
}

/* USER CODE BEGIN 1 */
/**
  * @brief  Request UART file mode for one owner.
  * @param  hold_mask Bit mask describing the requester.
  * @retval None
  */
void app_uart_request_file_mode(uint32_t hold_mask)
{
  if (hold_mask != 0U)
  {
    g_uart_file_hold_mask |= hold_mask;
    if ((hold_mask & APP_UART_FILE_HOLD_WEB) != 0U)
    {
      g_uart_web_file_hold_expire_tick = tx_time_get() + ((CFG_UART_FILE_WEB_TIMEOUT_TICKS > 0U) ? CFG_UART_FILE_WEB_TIMEOUT_TICKS : 1U);
    }
  }
}

/**
  * @brief  Release UART file mode for one owner.
  * @param  hold_mask Bit mask describing the requester.
  * @retval None
  */
void app_uart_release_file_mode(uint32_t hold_mask)
{
  if (hold_mask != 0U)
  {
    g_uart_file_hold_mask &= ~hold_mask;
    if ((hold_mask & APP_UART_FILE_HOLD_WEB) != 0U)
    {
      g_uart_web_file_hold_expire_tick = 0U;
    }
  }
}

/**
  * @brief  Report whether UART file mode is currently active.
  * @retval uint8_t 1 when file mode is active, otherwise 0.
  */
uint8_t app_uart_is_file_mode_active(void)
{
  return app_threadx_uart_file_mode_active_internal();
}

/**
  * @brief  Enable or disable visible-light YOLOv8n detection.
  * @param  enable Non-zero to run inference and draw boxes.
  * @retval None
  */
void app_yolov8n_set_enabled(uint8_t enable)
{
  uint8_t next_enable = (enable != 0U) ? 1U : 0U;
  uint8_t enable_changed = (g_yolov8n_runtime_enable != next_enable) ? 1U : 0U;

  g_yolov8n_runtime_enable = next_enable;
  if (tx_mutex_get(&g_yolov8n_mutex, TX_WAIT_FOREVER) == TX_SUCCESS)
  {
    if (enable_changed != 0U)
    {
      (void)memset(&g_yolov8n_result, 0, sizeof(g_yolov8n_result));
      g_yolov8n_model_ready = 0U;
      g_yolov8n_status = (next_enable != 0U) ?
                         YOLOV8N_STATUS_OK :
                         YOLOV8N_STATUS_INVALID_NETWORK_IO;
    }
    tx_mutex_put(&g_yolov8n_mutex);
  }
  if (enable_changed != 0U)
  {
    g_camera_render_generation++;
    __DMB();
  }
}

/**
  * @brief  Report whether visible-light YOLOv8n detection is enabled.
  * @retval uint8_t 1 when enabled, otherwise 0.
  */
uint8_t app_yolov8n_is_enabled(void)
{
  return g_yolov8n_runtime_enable;
}

/**
  * @brief  Format the current YOLO inference-time overlay text.
  * @param  buffer Destination text buffer.
  * @param  buffer_size Destination buffer size in bytes.
  * @retval uint8_t 1 when a valid inference result was available, otherwise 0.
  */
uint8_t app_yolov8n_get_overlay_text(char *buffer, uint32_t buffer_size)
{
  yolov8n_result_t result;

  if ((buffer == NULL) || (buffer_size == 0U))
  {
    return 0U;
  }
  buffer[0] = '\0';
  if (app_threadx_yolov8n_get_result_snapshot(&result) == 0U)
  {
    return 0U;
  }

  (void)snprintf(buffer,
                 buffer_size,
                 "YOLO %lums",
                 (unsigned long)result.inference_time_ms);
  return 1U;
}

/**
  * @brief  Collect YOLOv8n boxes for snapshot rendering.
  * @param  fullscreen Non-zero selects full-screen coordinates.
  * @param  box_array Output array receiving boxes.
  * @param  max_boxes Maximum number of output entries.
  * @retval uint32_t Number of boxes written.
  */
uint32_t app_yolov8n_snapshot_collect_boxes(uint8_t fullscreen,
                                            app_yolov8n_snapshot_box_t *box_array,
                                            uint32_t max_boxes)
{
  static const uint32_t class_colors_rgb888[YOLOV8N_CLASS_COUNT] =
  {
    0xFFFF00UL, 0x00FFFFUL, 0xFF00FFUL, 0xFFA500UL, 0x00FF00UL,
    0xFF0000UL, 0xFFFFFFUL, 0x0000FFUL, 0xADFF2FUL
  };
  yolov8n_result_t result;
  lv_obj_t *image_obj;
  uint32_t detection_index;
  uint32_t written_count = 0U;
  uint16_t image_width;
  uint16_t image_height;
  int32_t origin_x;
  int32_t origin_y;

  if ((box_array == NULL) || (max_boxes == 0U))
  {
    return 0U;
  }
  (void)memset(box_array, 0, sizeof(*box_array) * max_boxes);

  if ((g_camera_view_mode == APP_CAMERA_VIEW_THERMAL) ||
      (app_threadx_yolov8n_get_result_snapshot(&result) == 0U))
  {
    return 0U;
  }

  image_obj = (fullscreen != 0U) ? guider_ui.WidgetsDemo_fullscreen_preview_img
                                 : guider_ui.WidgetsDemo_preview_img;
  if (image_obj == NULL)
  {
    return 0U;
  }

  image_width = (uint16_t)lv_obj_get_width(image_obj);
  image_height = (uint16_t)lv_obj_get_height(image_obj);
  origin_x = (int32_t)lv_obj_get_x(image_obj);
  origin_y = (int32_t)lv_obj_get_y(image_obj);

  for (detection_index = 0U;
       (detection_index < result.detection_count) &&
       (detection_index < YOLOV8N_MAX_DETECTIONS) &&
       (written_count < max_boxes);
       detection_index++)
  {
    const yolov8n_detection_t *detection = &result.detections[detection_index];
    app_yolov8n_snapshot_box_t *box = &box_array[written_count];
    uint16_t x_min;
    uint16_t y_min;
    uint16_t x_max;
    uint16_t y_max;

    if ((detection->valid == 0U) || (detection->class_id >= YOLOV8N_CLASS_COUNT))
    {
      continue;
    }

    x_min = (uint16_t)(((uint32_t)detection->x_min * image_width) / YOLOV8N_CANVAS_WIDTH);
    y_min = (uint16_t)(((uint32_t)detection->y_min * image_height) / YOLOV8N_CANVAS_HEIGHT);
    x_max = (uint16_t)(((uint32_t)detection->x_max * image_width) / YOLOV8N_CANVAS_WIDTH);
    y_max = (uint16_t)(((uint32_t)detection->y_max * image_height) / YOLOV8N_CANVAS_HEIGHT);
    if ((x_max <= x_min) || (y_max <= y_min))
    {
      continue;
    }

    box->valid = 1U;
    box->x = (uint16_t)(origin_x + x_min);
    box->y = (uint16_t)(origin_y + y_min);
    box->width = (uint16_t)(x_max - x_min);
    box->height = (uint16_t)(y_max - y_min);
    box->border_color_rgb888 = class_colors_rgb888[detection->class_id];
    (void)snprintf(box->label_text,
                   sizeof(box->label_text),
                   "%s %u%%",
                   yolov8n_runtime_class_name(detection->class_id),
                   (unsigned int)((detection->confidence_permille + 5U) / 10U));
    written_count++;
  }

  return written_count;
}

/**
  * @brief  Apply libirtemp environment compensation to a temperature sample.
  * @param  emissivity Emissivity in range [0, 1].
  * @param  tau_q14 Atmospheric transmittance in Q14 format.
  * @param  ambient_temp_c Ambient temperature in degrees Celsius.
  * @param  source_temp_c Source temperature in degrees Celsius.
  * @param  corrected_temp_c Output compensated temperature pointer.
  * @retval 0 on success, -1 on error.
  */
static int32_t app_threadx_libirtemp_temp_correct(float emissivity,
                                                  uint16_t tau_q14,
                                                  float ambient_temp_c,
                                                  float source_temp_c,
                                                  float *corrected_temp_c)
{
  irtemp_error_t ret;

  if (corrected_temp_c == NULL)
  {
    return -1;
  }

  ret = temp_correct(emissivity, tau_q14, ambient_temp_c, source_temp_c, corrected_temp_c);
  if (ret != IRTEMP_SUCCESS)
  {
    return -1;
  }

  return 0;
}

/**
  * @brief  Convert one temp14 value to centi-degrees Celsius.
  * @param  temp14_value Raw temperature value in 1/16 K units.
  * @retval Temperature in 0.01 degrees Celsius.
  */
static int32_t app_threadx_temp14_to_centi_celsius(uint16_t temp14_value)
{
  int32_t scaled_temp;

  scaled_temp = ((int32_t)temp14_value * 100 + 8) / 16;
  scaled_temp -= 27315;

  return scaled_temp;
}

/**
  * @brief  Convert one temp14 value to compensated centi-degrees Celsius.
  * @param  temp14_value Raw temperature value in 1/16 K units.
  * @retval Compensated temperature in 0.01 degrees Celsius.
  */
static int32_t app_threadx_temp14_to_compensated_centi_celsius(uint16_t temp14_value)
{
  int32_t raw_temp_centi_c;
  float corrected_temp_c;

  raw_temp_centi_c = app_threadx_temp14_to_centi_celsius(temp14_value);
  corrected_temp_c = (float)raw_temp_centi_c / 100.0f;

  if (app_threadx_libirtemp_temp_correct(CFG_LIBIRTEMP_TEST_EMISSIVITY,
                                         CFG_LIBIRTEMP_TEST_TAU_Q14,
                                         CFG_LIBIRTEMP_TEST_AMBIENT_TEMP_C,
                                         corrected_temp_c,
                                         &corrected_temp_c) == 0)
  {
    return app_threadx_float_to_centi_celsius(corrected_temp_c);
  }

  return raw_temp_centi_c;
}

/**
  * @brief  Convert centi-degrees Celsius into the selected unit.
  * @param  temp_centi_c Temperature in 0.01 degrees Celsius.
  * @param  unit_celsius Non-zero for Celsius, zero for Fahrenheit.
  * @retval Temperature in the selected unit, still scaled by 100.
  */
static int32_t app_threadx_centi_celsius_to_unit_centi_celsius(int32_t temp_centi_c, uint8_t unit_celsius)
{
  if (unit_celsius != 0U)
  {
    return temp_centi_c;
  }

  return ((temp_centi_c * 9) / 5) + 3200;
}

/**
  * @brief  Convert a float temperature to centi-degrees Celsius.
  * @param  temp_c Temperature in degrees Celsius.
  * @retval Temperature in 0.01 degrees Celsius.
  */
static int32_t app_threadx_float_to_centi_celsius(float temp_c)
{
  float scaled_temp;

  scaled_temp = temp_c * 100.0f;
  if (scaled_temp >= 0.0f)
  {
    scaled_temp += 0.5f;
  }
  else
  {
    scaled_temp -= 0.5f;
  }

  return (int32_t)scaled_temp;
}

/**
  * @brief  Read one temp14 sample in the current preview/UART orientation.
  * @param  temp14_frame Pointer to the raw temp14 frame.
  * @param  frame_width Raw frame width.
  * @param  frame_height Raw frame height.
  * @param  preview_x X coordinate in preview-oriented space.
  * @param  preview_y Y coordinate in preview-oriented space.
  * @retval uint16_t Preview-oriented temp14 sample.
  */
static uint16_t app_threadx_temp14_get_preview_oriented_sample(const uint16_t *temp14_frame,
                                                               uint16_t frame_width,
                                                               uint16_t frame_height,
                                                               uint16_t preview_x,
                                                               uint16_t preview_y)
{
  uint16_t source_x = preview_x;
  uint16_t source_y = preview_y;

  if ((temp14_frame == NULL) || (frame_width == 0U) || (frame_height == 0U))
  {
    return 0U;
  }

  if (source_x >= frame_width)
  {
    source_x = (uint16_t)(frame_width - 1U);
  }

  if (source_y >= frame_height)
  {
    source_y = (uint16_t)(frame_height - 1U);
  }

  /* Mirror/flip is self-inverse, so the same transform maps preview coords back to raw source coords. */
  tiny1c_thermal_app_transform_frame_point(source_x, source_y, &source_x, &source_y);
  return temp14_frame[((uint32_t)source_y * (uint32_t)frame_width) + (uint32_t)source_x];
}

/**
  * @brief  Average four RGB565 pixels using a light 2x2 box filter.
  * @param  c00 Top-left RGB565 pixel.
  * @param  c10 Top-right RGB565 pixel.
  * @param  c01 Bottom-left RGB565 pixel.
  * @param  c11 Bottom-right RGB565 pixel.
  * @retval Averaged RGB565 pixel.
  */
static uint16_t app_threadx_rgb565_average4(uint16_t c00,
                                            uint16_t c10,
                                            uint16_t c01,
                                            uint16_t c11)
{
  uint32_t red;
  uint32_t green;
  uint32_t blue;

  red = ((uint32_t)((c00 >> 11) & 0x1FU) +
         (uint32_t)((c10 >> 11) & 0x1FU) +
         (uint32_t)((c01 >> 11) & 0x1FU) +
         (uint32_t)((c11 >> 11) & 0x1FU) + 2U) >> 2;

  green = ((uint32_t)((c00 >> 5) & 0x3FU) +
           (uint32_t)((c10 >> 5) & 0x3FU) +
           (uint32_t)((c01 >> 5) & 0x3FU) +
           (uint32_t)((c11 >> 5) & 0x3FU) + 2U) >> 2;

  blue = ((uint32_t)(c00 & 0x1FU) +
          (uint32_t)(c10 & 0x1FU) +
          (uint32_t)(c01 & 0x1FU) +
          (uint32_t)(c11 & 0x1FU) + 2U) >> 2;

  return (uint16_t)(((red & 0x1FU) << 11) |
                    ((green & 0x3FU) << 5) |
                    (blue & 0x1FU));
}

/**
  * @brief  Set the text of a status badge label.
  * @param  badge Badge container object.
  * @param  text New badge text.
  * @retval None
  */
static void app_threadx_gui_set_badge_text(lv_obj_t *badge, const char *text)
{
  lv_obj_t *label;
  lv_coord_t label_width;

  if ((badge == NULL) || (text == NULL))
  {
    return;
  }

  label = lv_obj_get_child(badge, 0);
  if (label != NULL)
  {
    label_width = lv_obj_get_width(badge) - 12;
    if (label_width < 8)
    {
      label_width = 8;
    }

    lv_label_set_text(label, text);
    lv_obj_set_width(label, label_width);
    lv_obj_set_style_text_align(label, LV_TEXT_ALIGN_CENTER, LV_PART_MAIN | LV_STATE_DEFAULT);

    lv_label_set_long_mode(label, LV_LABEL_LONG_CLIP);

    lv_obj_center(label);
  }
}

/**
  * @brief  Format a temperature badge text string.
  * @param  buffer Output buffer.
  * @param  buffer_size Output buffer size.
  * @param  prefix Text prefix.
  * @param  temp_centi_c Temperature in centi-degrees Celsius.
  * @retval None
  */
static void app_threadx_gui_format_temp_text(char *buffer, uint32_t buffer_size, const char *prefix, int32_t temp_centi_c, uint8_t unit_celsius)
{
  int32_t abs_temp_centi;
  int32_t temp_int;
  int32_t temp_frac;
  int32_t display_temp_centi;
  char unit_char;

  if ((buffer == NULL) || (buffer_size == 0U) || (prefix == NULL))
  {
    return;
  }

  display_temp_centi = app_threadx_centi_celsius_to_unit_centi_celsius(temp_centi_c, unit_celsius);
  unit_char = (unit_celsius != 0U) ? 'C' : 'F';

  abs_temp_centi = (display_temp_centi < 0) ? -display_temp_centi : display_temp_centi;
  temp_int = abs_temp_centi / 100;
  temp_frac = abs_temp_centi % 100;
  (void)snprintf(buffer,
                 buffer_size,
                 "%s%s%" PRId32 ".%02" PRId32 " %c",
                 prefix,
                 (display_temp_centi < 0) ? "-" : "",
                 temp_int,
                 temp_frac,
                 unit_char);
}

/**
  * @brief  Format the battery badge text from the latest cached battery state.
  * @param  buffer Output buffer.
  * @param  buffer_size Output buffer size.
  * @retval None
  */
static void app_threadx_gui_format_battery_text(char *buffer, uint32_t buffer_size)
{
  uint8_t battery_percent;
  uint8_t battery_valid;
  uint8_t battery_charge_state;
  const char *state_prefix;

  if ((buffer == NULL) || (buffer_size == 0U))
  {
    return;
  }

  battery_valid = g_battery_cache_valid;
  battery_percent = g_battery_cache_percent;
  battery_charge_state = g_battery_cache_charge_state;
  if (battery_valid == 0U)
  {
    (void)snprintf(buffer, buffer_size, "BAT --%%");
    return;
  }

  switch ((BQ27441_ChargeStatusTypeDef)battery_charge_state)
  {
    case BQ27441_CHARGE_STATUS_CHARGING:
      state_prefix = "CHG";
      break;

    case BQ27441_CHARGE_STATUS_DISCHARGING:
      state_prefix = "DSG";
      break;

    case BQ27441_CHARGE_STATUS_SLEEP:
    default:
      state_prefix = "BAT";
      break;
  }

  (void)snprintf(buffer, buffer_size, "%s %u%%", state_prefix, (unsigned)battery_percent);
}

/**
  * @brief  Format one short camera/YOLO status string for the top badge.
  * @param  buffer Output buffer pointer.
  * @param  buffer_size Output buffer size.
  * @retval None
  */
static void app_threadx_gui_format_ai_status_text(char *buffer, uint32_t buffer_size)
{
  if ((buffer == NULL) || (buffer_size == 0U))
  {
    return;
  }

#if ((CFG_TINY1C_CAPTURE_ONLY_DIAGNOSTIC != 0U) || \
     (CFG_TINY1C_REPAIR_DIAGNOSTIC != 0U))
  {
    uint32_t capture_stage = tiny1c_thermal_app_get_capture_diag_stage();
    uint32_t capture_errors = tiny1c_thermal_app_get_capture_error_count();
    (void)snprintf(buffer,
                   buffer_size,
                   "IR E%lu C%lu",
                   (unsigned long)capture_stage,
                   (unsigned long)capture_errors);
  }
  return;
#endif

  if (app_yolov8n_is_enabled() != 0U)
  {
    yolov8n_result_t result;

    if (g_camera_view_mode == APP_CAMERA_VIEW_THERMAL)
    {
      (void)snprintf(buffer, buffer_size, "YOLO VIS");
    }
    else if (g_yolov8n_status == YOLOV8N_STATUS_WEIGHTS_MISSING)
    {
      (void)snprintf(buffer, buffer_size, "YOLO NO W");
    }
    else if (g_yolov8n_status != YOLOV8N_STATUS_OK)
    {
      (void)snprintf(buffer, buffer_size, "YOLO E%ld", (long)g_yolov8n_status);
    }
    else if (app_threadx_yolov8n_get_result_snapshot(&result) == 0U)
    {
      (void)snprintf(buffer, buffer_size, "YOLO WAIT");
    }
    else if (result.detection_count == 0U)
    {
      (void)snprintf(buffer,
                     buffer_size,
                     "YOLO 0 %lums",
                     (unsigned long)result.inference_time_ms);
    }
    else
    {
      const yolov8n_detection_t *top = &result.detections[0];
      (void)snprintf(buffer,
                     buffer_size,
                     "%s %u%% %lums",
                     yolov8n_runtime_class_name(top->class_id),
                     (unsigned int)((top->confidence_permille + 5U) / 10U),
                     (unsigned long)result.inference_time_ms);
    }
    return;
  }

  if (g_camera_view_mode == APP_CAMERA_VIEW_THERMAL)
  {
    (void)snprintf(buffer, buffer_size, "IR READY");
  }
  else if (g_imx219_runtime_frame_counter != 0U)
  {
    (void)snprintf(buffer,
                   buffer_size,
                   "V P%u F%lu",
                   (unsigned int)g_imx219_phy_bitrate_mbps,
                   (unsigned long)g_imx219_runtime_frame_counter);
  }
  else if (g_imx219_last_csi_error_code != 0U)
  {
    (void)snprintf(buffer,
                   buffer_size,
                   "L%lX E%lX",
                   (unsigned long)g_imx219_csi_error_lane_mask,
                   (unsigned long)g_imx219_last_csi_error_code);
  }
  else
  {
    (void)snprintf(buffer,
                   buffer_size,
                   "V P%u NO FRAME",
                   (unsigned int)g_imx219_phy_bitrate_mbps);
  }
}


/**
  * @brief  Capture an illegal NPU/xSPI access event raised by RIF.
  * @param  PeriphId RIF peripheral identifier that triggered the fault.
  * @retval None
  */
void HAL_RIF_ILA_Callback(uint32_t PeriphId)
{
  g_yolov8n_iac_last_periph_id = PeriphId;
  g_yolov8n_iac_fault_count++;
  g_yolov8n_model_ready = 0U;
  g_yolov8n_status = YOLOV8N_STATUS_NPU_FAULT;
  HAL_RIF_IAC_DisableIT(PeriphId);
}

/**
  * @brief  Refresh the preview panel from the latest thermal frame.
  * @param  ui UI context.
  * @retval None
  */
static uint8_t app_threadx_gui_update_preview(lv_ui *ui)
{
  const uint16_t *temp14_frame;
  uint8_t mirror_enable;
  uint8_t flip_enable;
  uint16_t frame_width;
  uint16_t frame_height;
  uint32_t pixel_count;
  uint32_t pixel_index;
  uint16_t min_temp14;
  uint16_t max_temp14;
  uint16_t center_temp14;
  uint16_t min_temp_x = 0U;
  uint16_t min_temp_y = 0U;
  uint16_t max_temp_x = 0U;
  uint16_t max_temp_y = 0U;
  int32_t center_temp_centi_c;
  uint8_t unit_celsius;
  uint8_t extrema_cache_valid;

  if (ui == NULL)
  {
    return 0U;
  }

  temp14_frame = tiny1c_thermal_app_get_temp14_frame();
  if (temp14_frame == NULL)
  {
    return 0U;
  }

  frame_width = tiny1c_thermal_app_get_frame_width();
  frame_height = tiny1c_thermal_app_get_frame_height();
  mirror_enable = tiny1c_thermal_app_get_preview_mirror_enabled();
  flip_enable = tiny1c_thermal_app_get_preview_flip_enabled();
  unit_celsius = thermal_gui_is_unit_celsius();
  pixel_count = (uint32_t)frame_width * (uint32_t)frame_height;
  min_temp14 = 0xFFFFU;
  max_temp14 = 0U;
  extrema_cache_valid = g_extrema_cache_valid;
  if ((extrema_cache_valid != 0U) &&
      (g_extrema_cache_max_temp_x < frame_width) &&
      (g_extrema_cache_max_temp_y < frame_height) &&
      (g_extrema_cache_min_temp_x < frame_width) &&
      (g_extrema_cache_min_temp_y < frame_height))
  {
    max_temp14 = g_extrema_cache_max_temp14;
    min_temp14 = g_extrema_cache_min_temp14;
    max_temp_x = g_extrema_cache_max_temp_x;
    max_temp_y = g_extrema_cache_max_temp_y;
    min_temp_x = g_extrema_cache_min_temp_x;
    min_temp_y = g_extrema_cache_min_temp_y;
  }
  else
  {
    for (pixel_index = 0U; pixel_index < pixel_count; pixel_index++)
    {
      uint16_t pixel_temp14 = temp14_frame[pixel_index];

      if (pixel_temp14 < min_temp14)
      {
        min_temp14 = pixel_temp14;
        min_temp_x = (uint16_t)(pixel_index % frame_width);
        min_temp_y = (uint16_t)(pixel_index / frame_width);
      }
      if (pixel_temp14 > max_temp14)
      {
        max_temp14 = pixel_temp14;
        max_temp_x = (uint16_t)(pixel_index % frame_width);
        max_temp_y = (uint16_t)(pixel_index / frame_width);
      }
    }
  }

  center_temp14 = temp14_frame[((uint32_t)frame_height / 2U) * (uint32_t)frame_width + ((uint32_t)frame_width / 2U)];
  center_temp_centi_c = tiny1c_thermal_app_get_center_temp_centi_c();
  if (center_temp_centi_c == 0)
  {
    center_temp_centi_c = app_threadx_temp14_to_compensated_centi_celsius(center_temp14);
  }

  app_threadx_gui_update_preview_layer(ui->WidgetsDemo_preview_img,
                                       ui->WidgetsDemo_preview_center_temp,
                                       ui->WidgetsDemo_preview_max_temp,
                                       ui->WidgetsDemo_preview_min_temp,
                                       ui->WidgetsDemo_preview_max_marker,
                                       ui->WidgetsDemo_preview_min_marker,
                                       CFG_GUI_PREVIEW_WIDTH,
                                       CFG_GUI_PREVIEW_HEIGHT,
                                       frame_width,
                                       frame_height,
                                       mirror_enable,
                                       flip_enable,
                                       unit_celsius,
                                       min_temp14,
                                       max_temp14,
                                       center_temp_centi_c,
                                       min_temp_x,
                                       min_temp_y,
                                       max_temp_x,
                                       max_temp_y);
  app_threadx_gui_update_preview_layer(ui->WidgetsDemo_fullscreen_preview_img,
                                       ui->WidgetsDemo_fullscreen_preview_center_temp,
                                       ui->WidgetsDemo_fullscreen_preview_max_temp,
                                       ui->WidgetsDemo_fullscreen_preview_min_temp,
                                       ui->WidgetsDemo_fullscreen_preview_max_marker,
                                       ui->WidgetsDemo_fullscreen_preview_min_marker,
                                       CFG_GUI_FULLSCREEN_WIDTH,
                                       CFG_GUI_FULLSCREEN_HEIGHT,
                                       frame_width,
                                       frame_height,
                                       mirror_enable,
                                       flip_enable,
                                       unit_celsius,
                                       min_temp14,
                                       max_temp14,
                                       center_temp_centi_c,
                                       min_temp_x,
                                       min_temp_y,
                                       max_temp_x,
                                       max_temp_y);


  return 0U;
}

/**
  * @brief  Refresh the full-screen image buffer from the latest preview frame.
  * @param  None
  * @retval None
  */
static void app_threadx_gui_update_fullscreen_image(void)
{
  app_threadx_gui_render_camera_frame(g_gui_fullscreen_rgb565_frame,
                                      CFG_GUI_FULLSCREEN_WIDTH,
                                      CFG_GUI_FULLSCREEN_HEIGHT);
}

/**
  * @brief  Update one preview layer and its overlays.
  * @param  preview_img Preview image object.
  * @param  preview_center_temp Center-temperature badge.
  * @param  preview_max_temp Maximum-temperature badge.
  * @param  preview_min_temp Minimum-temperature badge.
  * @param  preview_max_marker Maximum marker label.
  * @param  preview_min_marker Minimum marker label.
  * @param  preview_width Rendered preview width in pixels.
  * @param  preview_height Rendered preview height in pixels.
  * @param  frame_width Temperature-frame width.
  * @param  frame_height Temperature-frame height.
  * @param  mirror_enable Mirror flag.
  * @param  flip_enable Flip flag.
  * @param  unit_celsius Unit selector flag.
  * @param  min_temp14 Minimum temperature sample.
  * @param  max_temp14 Maximum temperature sample.
  * @param  center_temp_centi_c Center temperature in centi-degrees Celsius.
  * @param  min_temp_x Minimum-sample X coordinate.
  * @param  min_temp_y Minimum-sample Y coordinate.
  * @param  max_temp_x Maximum-sample X coordinate.
  * @param  max_temp_y Maximum-sample Y coordinate.
  * @retval None
  */
static void app_threadx_gui_update_preview_layer(lv_obj_t *preview_img,
                                                 lv_obj_t *preview_center_temp,
                                                 lv_obj_t *preview_max_temp,
                                                 lv_obj_t *preview_min_temp,
                                                 lv_obj_t *preview_max_marker,
                                                 lv_obj_t *preview_min_marker,
                                                 uint16_t preview_width,
                                                 uint16_t preview_height,
                                                 uint16_t frame_width,
                                                 uint16_t frame_height,
                                                 uint8_t mirror_enable,
                                                 uint8_t flip_enable,
                                                 uint8_t unit_celsius,
                                                 uint16_t min_temp14,
                                                 uint16_t max_temp14,
                                                 int32_t center_temp_centi_c,
                                                 uint16_t min_temp_x,
                                                 uint16_t min_temp_y,
                                                 uint16_t max_temp_x,
                                                 uint16_t max_temp_y)
{
  int32_t image_x;
  int32_t image_y;
  int32_t max_disp_x;
  int32_t max_disp_y;
  int32_t min_disp_x;
  int32_t min_disp_y;
  int32_t max_label_x;
  int32_t max_label_y;
  int32_t min_label_x;
  int32_t min_label_y;
  char temp_text[32];

  if ((preview_img == NULL) || (preview_center_temp == NULL) || (preview_max_temp == NULL) || (preview_min_temp == NULL))
  {
    return;
  }

  app_threadx_gui_format_temp_text(temp_text, sizeof(temp_text), "Center ", center_temp_centi_c, unit_celsius);
  app_threadx_gui_set_badge_text(preview_center_temp, temp_text);

  app_threadx_gui_format_temp_text(temp_text, sizeof(temp_text), "Max ", app_threadx_temp14_to_compensated_centi_celsius(max_temp14), unit_celsius);
  app_threadx_gui_set_badge_text(preview_max_temp, temp_text);

  app_threadx_gui_format_temp_text(temp_text, sizeof(temp_text), "Min ", app_threadx_temp14_to_compensated_centi_celsius(min_temp14), unit_celsius);
  app_threadx_gui_set_badge_text(preview_min_temp, temp_text);

  if ((preview_max_marker == NULL) || (preview_min_marker == NULL))
  {
    return;
  }

  image_x = lv_obj_get_x(preview_img);
  image_y = lv_obj_get_y(preview_img);

  (void)mirror_enable;
  (void)flip_enable;
  tiny1c_thermal_app_transform_frame_point(max_temp_x, max_temp_y, &max_temp_x, &max_temp_y);
  tiny1c_thermal_app_transform_frame_point(min_temp_x, min_temp_y, &min_temp_x, &min_temp_y);
  max_disp_x = (int32_t)max_temp_x;
  max_disp_y = (int32_t)max_temp_y;
  min_disp_x = (int32_t)min_temp_x;
  min_disp_y = (int32_t)min_temp_y;

  max_label_x = image_x + (max_disp_x * (int32_t)preview_width) / (int32_t)frame_width + 4;
  max_label_y = image_y + (max_disp_y * (int32_t)preview_height) / (int32_t)frame_height - 12;
  min_label_x = image_x + (min_disp_x * (int32_t)preview_width) / (int32_t)frame_width + 4;
  min_label_y = image_y + (min_disp_y * (int32_t)preview_height) / (int32_t)frame_height - 12;

  if (max_label_x < image_x)
  {
    max_label_x = image_x;
  }
  if (max_label_y < image_y)
  {
    max_label_y = image_y;
  }
  if (min_label_x < image_x)
  {
    min_label_x = image_x;
  }
  if (min_label_y < image_y)
  {
    min_label_y = image_y;
  }
  if (max_label_x > (image_x + (int32_t)preview_width - 18))
  {
    max_label_x = image_x + (int32_t)preview_width - 18;
  }
  if (max_label_y > (image_y + (int32_t)preview_height - 18))
  {
    max_label_y = image_y + (int32_t)preview_height - 18;
  }
  if (min_label_x > (image_x + (int32_t)preview_width - 18))
  {
    min_label_x = image_x + (int32_t)preview_width - 18;
  }
  if (min_label_y > (image_y + (int32_t)preview_height - 18))
  {
    min_label_y = image_y + (int32_t)preview_height - 18;
  }

  lv_obj_set_pos(preview_max_marker, (lv_coord_t)max_label_x, (lv_coord_t)max_label_y);
  lv_obj_set_pos(preview_min_marker, (lv_coord_t)min_label_x, (lv_coord_t)min_label_y);
}

/**
  * @brief  Expand an RGB565 frame by an exact 4:5 ratio without per-pixel division.
  * @param  source_frame Source RGB565 frame.
  * @param  dest_frame Destination RGB565 frame.
  * @param  source_width Source frame width; must be a multiple of four.
  * @param  source_height Source frame height; must be a multiple of four.
  * @param  dest_width Destination frame width; must equal source width times 5/4.
  * @retval None
  */
static void app_threadx_gui_expand_frame_4_to_5(const uint16_t *source_frame,
                                                uint16_t *dest_frame,
                                                uint16_t source_width,
                                                uint16_t source_height,
                                                uint16_t dest_width)
{
  uint32_t source_y;
  uint32_t dest_y = 0U;

  for (source_y = 0U; source_y < source_height; source_y++)
  {
    const uint16_t *source_row = &source_frame[source_y * (uint32_t)source_width];
    uint16_t *dest_row = &dest_frame[dest_y * (uint32_t)dest_width];
    uint32_t source_x;
    uint32_t dest_x = 0U;

    for (source_x = 0U; source_x < source_width; source_x += 4U)
    {
      dest_row[dest_x] = source_row[source_x];
      dest_row[dest_x + 1U] = source_row[source_x + 1U];
      dest_row[dest_x + 2U] = source_row[source_x + 2U];
      dest_row[dest_x + 3U] = source_row[source_x + 2U];
      dest_row[dest_x + 4U] = source_row[source_x + 3U];
      dest_x += 5U;
    }

    dest_y++;
    if ((source_y & 3U) == 2U)
    {
      memcpy(&dest_frame[dest_y * (uint32_t)dest_width],
             dest_row,
             (size_t)dest_width * sizeof(uint16_t));
      dest_y++;
    }
  }
}

/**
  * @brief  Scale one RGB565 frame into a fixed GUI image buffer.
  * @param  source_frame Source RGB565 frame.
  * @param  dest_frame Destination RGB565 frame.
  * @param  source_width Source frame width.
  * @param  source_height Source frame height.
  * @param  dest_width Destination frame width.
  * @param  dest_height Destination frame height.
  * @retval None
  */
static void app_threadx_gui_build_scaled_frame(const uint16_t *source_frame,
                                               uint16_t *dest_frame,
                                               uint16_t source_width,
                                               uint16_t source_height,
                                               uint16_t dest_width,
                                               uint16_t dest_height)
{
  uint32_t dest_y;
  uint32_t dest_x;
  uint32_t source_x_step_q16;
  uint32_t source_y_step_q16;
  uint32_t source_y_q16;

  if ((source_frame == NULL) || (dest_frame == NULL) ||
      (source_width == 0U) || (source_height == 0U) ||
      (dest_width == 0U) || (dest_height == 0U))
  {
    return;
  }

  if ((source_width == dest_width) && (source_height == dest_height))
  {
    memcpy(dest_frame,
           source_frame,
           (size_t)source_width * (size_t)source_height * sizeof(uint16_t));
    return;
  }

  if (((source_width & 3U) == 0U) &&
      ((source_height & 3U) == 0U) &&
      (((uint32_t)source_width * 5U) == ((uint32_t)dest_width * 4U)) &&
      (((uint32_t)source_height * 5U) == ((uint32_t)dest_height * 4U)))
  {
    app_threadx_gui_expand_frame_4_to_5(source_frame,
                                        dest_frame,
                                        source_width,
                                        source_height,
                                        dest_width);
    return;
  }

  source_x_step_q16 = ((uint32_t)source_width << 16) / dest_width;
  source_y_step_q16 = ((uint32_t)source_height << 16) / dest_height;
  source_y_q16 = source_y_step_q16 / 2U;

  for (dest_y = 0U; dest_y < dest_height; dest_y++)
  {
    uint32_t src_y = source_y_q16 >> 16;
    uint32_t dest_row_index = dest_y * (uint32_t)dest_width;
    uint32_t src_row_index;
    uint32_t source_x_q16 = source_x_step_q16 / 2U;

    if (src_y >= source_height)
    {
      src_y = (uint32_t)source_height - 1U;
    }
    src_row_index = src_y * (uint32_t)source_width;

    for (dest_x = 0U; dest_x < dest_width; dest_x++)
    {
      uint32_t src_x = source_x_q16 >> 16;
      if (src_x >= source_width)
      {
        src_x = (uint32_t)source_width - 1U;
      }
      dest_frame[dest_row_index + dest_x] = source_frame[src_row_index + src_x];
      source_x_q16 += source_x_step_q16;
    }
    source_y_q16 += source_y_step_q16;
  }
}

/**
  * @brief  Select the camera image shown by the GUI.
  * @param  mode Thermal, visible-light, or fusion view.
  * @retval None
  */
void app_camera_view_set_mode(app_camera_view_mode_t mode)
{
  if (mode > APP_CAMERA_VIEW_FUSION)
  {
    mode = APP_CAMERA_VIEW_THERMAL;
  }

  if (g_camera_view_mode != mode)
  {
    g_camera_view_mode = mode;
    g_camera_render_generation++;
    __DMB();
  }
}

/**
  * @brief  Read the active camera view mode.
  * @retval app_camera_view_mode_t Current GUI view mode.
  */
app_camera_view_mode_t app_camera_view_get_mode(void)
{
  return g_camera_view_mode;
}

/**
  * @brief  Copy the current visible-light alignment parameters.
  * @param  alignment Destination parameter structure.
  * @retval None
  */
void app_camera_alignment_get(app_camera_alignment_t *alignment)
{
  if (alignment == NULL)
  {
    return;
  }

  alignment->offset_x = g_camera_alignment.offset_x;
  alignment->offset_y = g_camera_alignment.offset_y;
  alignment->scale_permille = g_camera_alignment.scale_permille;
  alignment->visible_alpha = g_camera_alignment.visible_alpha;
  alignment->rotation_quadrants = g_camera_alignment.rotation_quadrants;
  alignment->flip_horizontal = g_camera_alignment.flip_horizontal;
  alignment->flip_vertical = g_camera_alignment.flip_vertical;
}

/**
  * @brief  Apply bounded incremental alignment changes to the visible layer.
  * @param  delta_x Horizontal movement in 640x480 canvas pixels.
  * @param  delta_y Vertical movement in 640x480 canvas pixels.
  * @param  delta_scale_permille Scale change in one-thousandths.
  * @param  delta_alpha Hotspot-overlay alpha change.
  * @retval None
  */
void app_camera_alignment_adjust(int16_t delta_x,
                                 int16_t delta_y,
                                 int16_t delta_scale_permille,
                                 int16_t delta_alpha)
{
  int32_t offset_x = (int32_t)g_camera_alignment.offset_x + delta_x;
  int32_t offset_y = (int32_t)g_camera_alignment.offset_y + delta_y;
  int32_t scale = (int32_t)g_camera_alignment.scale_permille + delta_scale_permille;
  int32_t alpha = (int32_t)g_camera_alignment.visible_alpha + delta_alpha;

  if (offset_x < CFG_CAMERA_ALIGNMENT_OFFSET_MIN_X) offset_x = CFG_CAMERA_ALIGNMENT_OFFSET_MIN_X;
  if (offset_x > CFG_CAMERA_ALIGNMENT_OFFSET_MAX_X) offset_x = CFG_CAMERA_ALIGNMENT_OFFSET_MAX_X;
  if (offset_y < CFG_CAMERA_ALIGNMENT_OFFSET_MIN_Y) offset_y = CFG_CAMERA_ALIGNMENT_OFFSET_MIN_Y;
  if (offset_y > CFG_CAMERA_ALIGNMENT_OFFSET_MAX_Y) offset_y = CFG_CAMERA_ALIGNMENT_OFFSET_MAX_Y;
  if (scale < (int32_t)CFG_CAMERA_ALIGNMENT_SCALE_MIN) scale = CFG_CAMERA_ALIGNMENT_SCALE_MIN;
  if (scale > (int32_t)CFG_CAMERA_ALIGNMENT_SCALE_MAX) scale = CFG_CAMERA_ALIGNMENT_SCALE_MAX;
  if (alpha < 0) alpha = 0;
  if (alpha > 255) alpha = 255;

  g_camera_alignment.offset_x = (int16_t)offset_x;
  g_camera_alignment.offset_y = (int16_t)offset_y;
  g_camera_alignment.scale_permille = (uint16_t)scale;
  g_camera_alignment.visible_alpha = (uint8_t)alpha;
  g_camera_render_generation++;
  __DMB();
}

/**
  * @brief  Rotate the registered visible-light layer clockwise by 90 degrees.
  * @retval None
  */
void app_camera_alignment_rotate_90(void)
{
  g_camera_alignment.rotation_quadrants =
      (uint8_t)((g_camera_alignment.rotation_quadrants + 1U) & 0x03U);
  g_camera_render_generation++;
  __DMB();
}

/**
  * @brief  Toggle horizontal mirroring in fusion-screen coordinates.
  * @retval None
  */
void app_camera_alignment_toggle_flip_horizontal(void)
{
  g_camera_alignment.flip_horizontal =
      (g_camera_alignment.flip_horizontal == 0U) ? 1U : 0U;
  g_camera_render_generation++;
  __DMB();
}

/**
  * @brief  Toggle vertical mirroring in fusion-screen coordinates.
  * @retval None
  */
void app_camera_alignment_toggle_flip_vertical(void)
{
  g_camera_alignment.flip_vertical =
      (g_camera_alignment.flip_vertical == 0U) ? 1U : 0U;
  g_camera_render_generation++;
  __DMB();
}

/**
  * @brief  Restore the configured default alignment and 50 percent hotspot alpha.
  * @retval None
  */
void app_camera_alignment_reset(void)
{
  g_camera_alignment.offset_x = CFG_CAMERA_ALIGNMENT_DEFAULT_OFFSET_X;
  g_camera_alignment.offset_y = CFG_CAMERA_ALIGNMENT_DEFAULT_OFFSET_Y;
  g_camera_alignment.scale_permille = CFG_CAMERA_ALIGNMENT_DEFAULT_SCALE;
  g_camera_alignment.visible_alpha = CFG_CAMERA_ALIGNMENT_DEFAULT_ALPHA;
  g_camera_alignment.rotation_quadrants = CFG_CAMERA_ALIGNMENT_DEFAULT_ROTATION;
  g_camera_alignment.flip_horizontal = CFG_CAMERA_ALIGNMENT_DEFAULT_FLIP_HORIZONTAL;
  g_camera_alignment.flip_vertical = CFG_CAMERA_ALIGNMENT_DEFAULT_FLIP_VERTICAL;
  g_camera_render_generation++;
  __DMB();
}

/**
  * @brief  Return the latest completed IMX219 capture buffer.
  * @retval const uint16_t* Completed RGB565 frame, or NULL before the first frame.
  */
static const uint16_t *app_threadx_imx219_get_completed_frame(void)
{
  uintptr_t frame_address;

  __DMB();
  frame_address = g_imx219_completed_frame_address;
  if ((frame_address != (uintptr_t)g_imx219_rgb565_frame_a) &&
      (frame_address != (uintptr_t)g_imx219_rgb565_frame_b))
  {
    return NULL;
  }

  return (const uint16_t *)frame_address;
}

/**
  * @brief  Return the latest complete native-resolution fusion frame.
  * @retval const uint16_t* Completed 256x192 RGB565 frame, or NULL before the first frame.
  */
static const uint16_t *app_threadx_fusion_get_completed_frame(void)
{
  uintptr_t frame_address;

  __DMB();
  frame_address = g_fusion_completed_frame_address;
  if ((frame_address != (uintptr_t)g_fusion_rgb565_frame_a) &&
      (frame_address != (uintptr_t)g_fusion_rgb565_frame_b))
  {
    return NULL;
  }

  return (const uint16_t *)frame_address;
}

/**
  * @brief  Blend a pure-red hotspot marker over one RGB565 camera pixel.
  * @param  visible_pixel Registered IMX219 RGB565 pixel.
  * @param  alpha Red-overlay opacity in the range 0..255.
  * @retval uint16_t Red-highlighted RGB565 pixel.
  */
static uint16_t app_threadx_fusion_blend_hot_red(uint16_t visible_pixel, uint32_t alpha)
{
  uint32_t inverse_alpha;
  uint32_t red;
  uint32_t green;
  uint32_t blue;

  if (alpha > 255U)
  {
    alpha = 255U;
  }

  inverse_alpha = 256U - alpha;
  red = (((((uint32_t)visible_pixel >> 11) & 0x1FU) * inverse_alpha) +
         (31U * alpha) + 128U) >> 8;
  green = (((((uint32_t)visible_pixel >> 5) & 0x3FU) * inverse_alpha) + 128U) >> 8;
  blue = ((((uint32_t)visible_pixel & 0x1FU) * inverse_alpha) + 128U) >> 8;

  return (uint16_t)((red << 11) | (green << 5) | blue);
}

/**
  * @brief  Reject isolated hot pixels with a five-point thermal cross.
  * @param  temp14_frame Preview-oriented source temperature frame.
  * @param  x Native-grid X coordinate.
  * @param  y Native-grid Y coordinate.
  * @param  hot_threshold Temperature threshold in kelvin*16 counts.
  * @retval uint8_t Non-zero when at least three cross samples are hot.
  */
static uint8_t app_threadx_fusion_hot_neighbour_supported(const uint16_t *temp14_frame,
                                                           uint16_t x,
                                                           uint16_t y,
                                                           uint32_t hot_threshold)
{
  uint32_t hot_count = 1U;

  if ((x > 0U) &&
      ((uint32_t)app_threadx_temp14_get_preview_oriented_sample(
           temp14_frame,
           CFG_FUSION_NATIVE_WIDTH,
           CFG_FUSION_NATIVE_HEIGHT,
           (uint16_t)(x - 1U),
           y) > hot_threshold))
  {
    hot_count++;
  }
  if (((uint32_t)x + 1U < CFG_FUSION_NATIVE_WIDTH) &&
      ((uint32_t)app_threadx_temp14_get_preview_oriented_sample(
           temp14_frame,
           CFG_FUSION_NATIVE_WIDTH,
           CFG_FUSION_NATIVE_HEIGHT,
           (uint16_t)(x + 1U),
           y) > hot_threshold))
  {
    hot_count++;
  }
  if ((y > 0U) &&
      ((uint32_t)app_threadx_temp14_get_preview_oriented_sample(
           temp14_frame,
           CFG_FUSION_NATIVE_WIDTH,
           CFG_FUSION_NATIVE_HEIGHT,
           x,
           (uint16_t)(y - 1U)) > hot_threshold))
  {
    hot_count++;
  }
  if (((uint32_t)y + 1U < CFG_FUSION_NATIVE_HEIGHT) &&
      ((uint32_t)app_threadx_temp14_get_preview_oriented_sample(
           temp14_frame,
           CFG_FUSION_NATIVE_WIDTH,
           CFG_FUSION_NATIVE_HEIGHT,
           x,
           (uint16_t)(y + 1U)) > hot_threshold))
  {
    hot_count++;
  }

  return (hot_count >= CFG_FUSION_HOT_NEIGHBOUR_MIN) ? 1U : 0U;
}

/**
  * @brief  Build a visible-first hotspot overlay at the native 256x192 grid.
  * @param  dest_frame Destination native-resolution RGB565 frame.
  * @retval uint8_t Non-zero when a complete visible source frame was available.
  *
  * Registered IMX219 color is the base image. Calibrated temp14 contributes no
  * color below the adaptive hotspot threshold; only the hottest third of a
  * frame that rises at least 4 deg C receives a neighbour-filtered red overlay.
  */
static uint8_t app_threadx_fusion_build_native_frame(uint16_t *dest_frame)
{
  const uint16_t *visible_frame = app_threadx_imx219_get_completed_frame();
  const uint16_t *temp14_frame = tiny1c_thermal_app_get_temp14_frame();
  app_camera_alignment_t alignment;
  tiny1c_thermal_extrema_t extrema;
  uint32_t hot_ramp_start = 0U;
  uint32_t hot_ramp_end = 0U;
  uint8_t hot_range_valid = 0U;
  uint32_t x;
  uint32_t y;

  if ((dest_frame == NULL) || (visible_frame == NULL))
  {
    return 0U;
  }

  app_camera_alignment_get(&alignment);
  if (alignment.scale_permille == 0U)
  {
    alignment.scale_permille = CFG_CAMERA_ALIGNMENT_DEFAULT_SCALE;
  }

  for (x = 0U; x < CFG_FUSION_NATIVE_WIDTH; x++)
  {
    int32_t canvas_x = (int32_t)((x * CFG_CAMERA_CANVAS_WIDTH) / CFG_FUSION_NATIVE_WIDTH);
    int32_t aligned_x =
        ((canvas_x - alignment.offset_x - (int32_t)(CFG_CAMERA_CANVAS_WIDTH / 2U)) * 1000) /
        (int32_t)alignment.scale_permille;
    int32_t common_coord;
    int32_t source_coord;

    if (alignment.flip_horizontal != 0U)
    {
      aligned_x = -aligned_x;
    }

    if ((alignment.rotation_quadrants & 0x01U) == 0U)
    {
      common_coord = (int32_t)(CFG_CAMERA_CANVAS_WIDTH / 2U) +
                     ((alignment.rotation_quadrants == 0U) ? aligned_x : -aligned_x);
      source_coord = (common_coord * (int32_t)CFG_IMX219_FRAME_WIDTH) /
                     (int32_t)CFG_CAMERA_CANVAS_WIDTH;
      g_fusion_visible_x_map[x] =
          ((source_coord >= 0) && (source_coord < (int32_t)CFG_IMX219_FRAME_WIDTH)) ?
          (int16_t)source_coord : (int16_t)-1;
    }
    else
    {
      common_coord = (int32_t)(CFG_CAMERA_CANVAS_HEIGHT / 2U) +
                     ((alignment.rotation_quadrants == 1U) ? -aligned_x : aligned_x);
      source_coord = (common_coord * (int32_t)CFG_IMX219_FRAME_HEIGHT) /
                     (int32_t)CFG_CAMERA_CANVAS_HEIGHT;
      g_fusion_visible_x_map[x] =
          ((source_coord >= 0) && (source_coord < (int32_t)CFG_IMX219_FRAME_HEIGHT)) ?
          (int16_t)source_coord : (int16_t)-1;
    }
  }

  for (y = 0U; y < CFG_FUSION_NATIVE_HEIGHT; y++)
  {
    int32_t canvas_y = (int32_t)((y * CFG_CAMERA_CANVAS_HEIGHT) / CFG_FUSION_NATIVE_HEIGHT);
    int32_t aligned_y =
        ((canvas_y - alignment.offset_y - (int32_t)(CFG_CAMERA_CANVAS_HEIGHT / 2U)) * 1000) /
        (int32_t)alignment.scale_permille;
    int32_t common_coord;
    int32_t source_coord;

    if (alignment.flip_vertical != 0U)
    {
      aligned_y = -aligned_y;
    }

    if ((alignment.rotation_quadrants & 0x01U) == 0U)
    {
      common_coord = (int32_t)(CFG_CAMERA_CANVAS_HEIGHT / 2U) +
                     ((alignment.rotation_quadrants == 0U) ? aligned_y : -aligned_y);
      source_coord = (common_coord * (int32_t)CFG_IMX219_FRAME_HEIGHT) /
                     (int32_t)CFG_CAMERA_CANVAS_HEIGHT;
      g_fusion_visible_y_map[y] =
          ((source_coord >= 0) && (source_coord < (int32_t)CFG_IMX219_FRAME_HEIGHT)) ?
          (int16_t)source_coord : (int16_t)-1;
    }
    else
    {
      common_coord = (int32_t)(CFG_CAMERA_CANVAS_WIDTH / 2U) +
                     ((alignment.rotation_quadrants == 1U) ? aligned_y : -aligned_y);
      source_coord = (common_coord * (int32_t)CFG_IMX219_FRAME_WIDTH) /
                     (int32_t)CFG_CAMERA_CANVAS_WIDTH;
      g_fusion_visible_y_map[y] =
          ((source_coord >= 0) && (source_coord < (int32_t)CFG_IMX219_FRAME_WIDTH)) ?
          (int16_t)source_coord : (int16_t)-1;
    }
  }

  if ((temp14_frame != NULL) &&
      (tiny1c_thermal_app_get_frame_extrema(&extrema) != 0U) &&
      (extrema.max_temp14 > extrema.min_temp14))
  {
    uint32_t frame_span = (uint32_t)extrema.max_temp14 - (uint32_t)extrema.min_temp14;

    if (frame_span >= CFG_FUSION_HOT_MIN_RISE_TEMP14)
    {
      uint32_t top_range = frame_span / CFG_FUSION_HOT_TOP_RANGE_DIVISOR;
      uint32_t minimum_hot = (uint32_t)extrema.min_temp14 + CFG_FUSION_HOT_MIN_RISE_TEMP14;
      uint32_t relative_hot = (uint32_t)extrema.max_temp14 - top_range;

      hot_ramp_start = (relative_hot > minimum_hot) ? relative_hot : minimum_hot;
      hot_ramp_end = (uint32_t)extrema.max_temp14;
      hot_range_valid = (hot_ramp_end > hot_ramp_start) ? 1U : 0U;
    }
  }

  app_threadx_dcache_invalidate_by_addr((void *)visible_frame, CFG_IMX219_FRAME_BYTES);

  for (y = 0U; y < CFG_FUSION_NATIVE_HEIGHT; y++)
  {
    uint32_t dest_row = y * CFG_FUSION_NATIVE_WIDTH;

    for (x = 0U; x < CFG_FUSION_NATIVE_WIDTH; x++)
    {
      int16_t source_x;
      int16_t source_y;
      uint16_t output_pixel = 0U;

      if ((alignment.rotation_quadrants & 0x01U) == 0U)
      {
        source_x = g_fusion_visible_x_map[x];
        source_y = g_fusion_visible_y_map[y];
      }
      else
      {
        source_x = g_fusion_visible_y_map[y];
        source_y = g_fusion_visible_x_map[x];
      }

      if ((source_x >= 0) && (source_y >= 0))
      {
        output_pixel =
            visible_frame[((uint32_t)source_y * CFG_IMX219_FRAME_WIDTH) + (uint32_t)source_x];

        if (hot_range_valid != 0U)
        {
          uint16_t temp14_value = app_threadx_temp14_get_preview_oriented_sample(
              temp14_frame,
              CFG_FUSION_NATIVE_WIDTH,
              CFG_FUSION_NATIVE_HEIGHT,
              (uint16_t)x,
              (uint16_t)y);

          if (((uint32_t)temp14_value > hot_ramp_start) &&
              (app_threadx_fusion_hot_neighbour_supported(
                   temp14_frame,
                   (uint16_t)x,
                   (uint16_t)y,
                   hot_ramp_start) != 0U))
          {
            uint32_t hot_alpha =
                (((uint32_t)temp14_value - hot_ramp_start) *
                 (uint32_t)alignment.visible_alpha) /
                (hot_ramp_end - hot_ramp_start);

            if (hot_alpha > (uint32_t)alignment.visible_alpha)
            {
              hot_alpha = (uint32_t)alignment.visible_alpha;
            }
            output_pixel = app_threadx_fusion_blend_hot_red(output_pixel, hot_alpha);
          }
        }
      }

      dest_frame[dest_row + x] = output_pixel;
    }
  }

  return 1U;
}

/**
  * @brief  Transform the visible frame into the 512x384 GUI coordinate system.
  * @retval uint8_t 1 when a visible frame was available, otherwise 0.
  */
static uint8_t app_threadx_gui_build_camera_canvas(void)
{
  const uint16_t *visible_frame = app_threadx_imx219_get_completed_frame();
  app_camera_alignment_t alignment;
  uint32_t x;
  uint32_t y;

  app_camera_alignment_get(&alignment);
  if (visible_frame == NULL)
  {
    memset(g_gui_camera_canvas_rgb565, 0, sizeof(g_gui_camera_canvas_rgb565));
    return 0U;
  }

  app_threadx_dcache_invalidate_by_addr((void *)visible_frame, CFG_IMX219_FRAME_BYTES);

  for (x = 0U; x < CFG_CAMERA_CANVAS_WIDTH; x++)
  {
    int32_t aligned_x =
        (((int32_t)x - alignment.offset_x - (int32_t)(CFG_CAMERA_CANVAS_WIDTH / 2U)) * 1000) /
        (int32_t)alignment.scale_permille;
    int32_t common_coord;
    int32_t source_coord;

    if (alignment.flip_horizontal != 0U)
    {
      aligned_x = -aligned_x;
    }

    if ((alignment.rotation_quadrants & 0x01U) == 0U)
    {
      common_coord = (int32_t)(CFG_CAMERA_CANVAS_WIDTH / 2U) +
                     ((alignment.rotation_quadrants == 0U) ? aligned_x : -aligned_x);
      source_coord = (common_coord * (int32_t)CFG_IMX219_FRAME_WIDTH) /
                     (int32_t)CFG_CAMERA_CANVAS_WIDTH;
      g_gui_visible_x_map[x] =
          ((source_coord >= 0) && (source_coord < (int32_t)CFG_IMX219_FRAME_WIDTH)) ?
          (int16_t)source_coord : (int16_t)-1;
    }
    else
    {
      common_coord = (int32_t)(CFG_CAMERA_CANVAS_HEIGHT / 2U) +
                     ((alignment.rotation_quadrants == 1U) ? -aligned_x : aligned_x);
      source_coord = (common_coord * (int32_t)CFG_IMX219_FRAME_HEIGHT) /
                     (int32_t)CFG_CAMERA_CANVAS_HEIGHT;
      g_gui_visible_x_map[x] =
          ((source_coord >= 0) && (source_coord < (int32_t)CFG_IMX219_FRAME_HEIGHT)) ?
          (int16_t)source_coord : (int16_t)-1;
    }
  }

  for (y = 0U; y < CFG_CAMERA_CANVAS_HEIGHT; y++)
  {
    int32_t aligned_y =
        (((int32_t)y - alignment.offset_y - (int32_t)(CFG_CAMERA_CANVAS_HEIGHT / 2U)) * 1000) /
        (int32_t)alignment.scale_permille;
    int32_t common_coord;
    int32_t source_coord;

    if (alignment.flip_vertical != 0U)
    {
      aligned_y = -aligned_y;
    }

    if ((alignment.rotation_quadrants & 0x01U) == 0U)
    {
      common_coord = (int32_t)(CFG_CAMERA_CANVAS_HEIGHT / 2U) +
                     ((alignment.rotation_quadrants == 0U) ? aligned_y : -aligned_y);
      source_coord = (common_coord * (int32_t)CFG_IMX219_FRAME_HEIGHT) /
                     (int32_t)CFG_CAMERA_CANVAS_HEIGHT;
      g_gui_visible_y_map[y] =
          ((source_coord >= 0) && (source_coord < (int32_t)CFG_IMX219_FRAME_HEIGHT)) ?
          (int16_t)source_coord : (int16_t)-1;
    }
    else
    {
      common_coord = (int32_t)(CFG_CAMERA_CANVAS_WIDTH / 2U) +
                     ((alignment.rotation_quadrants == 1U) ? aligned_y : -aligned_y);
      source_coord = (common_coord * (int32_t)CFG_IMX219_FRAME_WIDTH) /
                     (int32_t)CFG_CAMERA_CANVAS_WIDTH;
      g_gui_visible_y_map[y] =
          ((source_coord >= 0) && (source_coord < (int32_t)CFG_IMX219_FRAME_WIDTH)) ?
          (int16_t)source_coord : (int16_t)-1;
    }
  }

  memset(g_gui_camera_canvas_rgb565, 0, sizeof(g_gui_camera_canvas_rgb565));

  for (y = 0U; y < CFG_CAMERA_CANVAS_HEIGHT; y++)
  {
    uint32_t canvas_row = y * CFG_CAMERA_CANVAS_WIDTH;

    for (x = 0U; x < CFG_CAMERA_CANVAS_WIDTH; x++)
    {
      int32_t source_x;
      int32_t source_y;
      uint32_t canvas_index = canvas_row + x;
      uint16_t visible_pixel;

      if ((alignment.rotation_quadrants & 0x01U) == 0U)
      {
        source_x = g_gui_visible_x_map[x];
        source_y = g_gui_visible_y_map[y];
      }
      else
      {
        source_x = g_gui_visible_y_map[y];
        source_y = g_gui_visible_x_map[x];
      }

      if ((source_x < 0) || (source_y < 0))
      {
        continue;
      }
      visible_pixel =
          visible_frame[((uint32_t)source_y * CFG_IMX219_FRAME_WIDTH) + (uint32_t)source_x];

      g_gui_camera_canvas_rgb565[canvas_index] = visible_pixel;
    }
  }

  return 1U;
}

/**
  * @brief  Render the selected camera view into a GUI image buffer.
  * @param  dest_frame Destination RGB565 frame.
  * @param  dest_width Destination width.
  * @param  dest_height Destination height.
  * @retval None
  */
static void app_threadx_gui_render_camera_frame(uint16_t *dest_frame,
                                                uint16_t dest_width,
                                                uint16_t dest_height)
{
  const uint16_t *source_frame;
  uint16_t source_width;
  uint16_t source_height;

  if (g_camera_view_mode == APP_CAMERA_VIEW_THERMAL)
  {
    source_frame = tiny1c_thermal_app_get_rgb565_frame();
    source_width = tiny1c_thermal_app_get_preview_width();
    source_height = tiny1c_thermal_app_get_preview_height();
  }
  else if (g_camera_view_mode == APP_CAMERA_VIEW_VISIBLE)
  {
    (void)app_threadx_gui_build_camera_canvas();
    source_frame = g_gui_camera_canvas_rgb565;
    source_width = CFG_CAMERA_CANVAS_WIDTH;
    source_height = CFG_CAMERA_CANVAS_HEIGHT;
  }
  else
  {
    source_frame = app_threadx_fusion_get_completed_frame();
    if (source_frame != NULL)
    {
      source_width = CFG_FUSION_NATIVE_WIDTH;
      source_height = CFG_FUSION_NATIVE_HEIGHT;
    }
    else
    {
      source_frame = tiny1c_thermal_app_get_rgb565_frame();
      source_width = tiny1c_thermal_app_get_preview_width();
      source_height = tiny1c_thermal_app_get_preview_height();
    }
  }

  app_threadx_gui_build_scaled_frame(source_frame,
                                     dest_frame,
                                     source_width,
                                     source_height,
                                     dest_width,
                                     dest_height);
}
static void app_threadx_dcache_clean_by_addr(void *buffer_addr, uint32_t buffer_size)
{
  uintptr_t start_addr;
  uintptr_t end_addr;

  if ((buffer_addr == NULL) || (buffer_size == 0U))
  {
    return;
  }

  start_addr = ((uintptr_t)buffer_addr) & ~((uintptr_t)31U);
  end_addr = (((uintptr_t)buffer_addr + (uintptr_t)buffer_size + (uintptr_t)31U) & ~((uintptr_t)31U));
  SCB_CleanDCache_by_Addr((uint32_t *)start_addr, (int32_t)(end_addr - start_addr));
}

/**
  * @brief  Invalidate one address range from D-Cache with 32-byte alignment.
  * @param  buffer_addr Buffer start address.
  * @param  buffer_size Buffer size in bytes.
  * @retval None
  */
static void app_threadx_dcache_invalidate_by_addr(void *buffer_addr, uint32_t buffer_size)
{
  uintptr_t start_addr;
  uintptr_t end_addr;

  if ((buffer_addr == NULL) || (buffer_size == 0U))
  {
    return;
  }

  start_addr = ((uintptr_t)buffer_addr) & ~((uintptr_t)31U);
  end_addr = (((uintptr_t)buffer_addr + (uintptr_t)buffer_size + (uintptr_t)31U) & ~((uintptr_t)31U));
  SCB_InvalidateDCache_by_Addr((uint32_t *)start_addr, (int32_t)(end_addr - start_addr));
}

/**
  * @brief  Track the last epoch-block index reached by one thermal-network execution.
  * @param  ctype Runtime callback type.
  * @param  nn_instance Network instance pointer.
  * @param  epoch_block Epoch-block pointer associated with this callback.
  * @retval None
  */
static uint8_t app_threadx_yolov8n_get_result_snapshot(yolov8n_result_t *result_ptr)
{
  uint8_t result_valid = 0U;

  if ((result_ptr == NULL) ||
      (app_yolov8n_is_enabled() == 0U) ||
      (g_yolov8n_model_ready == 0U))
  {
    return 0U;
  }

  if (tx_mutex_get(&g_yolov8n_mutex, TX_NO_WAIT) == TX_SUCCESS)
  {
    if ((g_yolov8n_model_ready != 0U) && (g_yolov8n_result.valid != 0U))
    {
      *result_ptr = g_yolov8n_result;
      result_valid = 1U;
    }
    tx_mutex_put(&g_yolov8n_mutex);
  }

  return result_valid;
}

/**
  * @brief  Return one compact 5x7 glyph used by the RGB565 YOLO overlay.
  * @param  character ASCII digit, letter or percent sign.
  * @retval const uint8_t* Seven five-bit rows, or NULL for a blank glyph.
  */
static const uint8_t *app_threadx_gui_yolo_glyph5x7(char character)
{
  static const uint8_t glyphs[37][7] =
  {
    {0x0EU, 0x11U, 0x13U, 0x15U, 0x19U, 0x11U, 0x0EU}, /* 0 */
    {0x04U, 0x0CU, 0x04U, 0x04U, 0x04U, 0x04U, 0x0EU}, /* 1 */
    {0x0EU, 0x11U, 0x01U, 0x02U, 0x04U, 0x08U, 0x1FU}, /* 2 */
    {0x1EU, 0x01U, 0x01U, 0x0EU, 0x01U, 0x01U, 0x1EU}, /* 3 */
    {0x02U, 0x06U, 0x0AU, 0x12U, 0x1FU, 0x02U, 0x02U}, /* 4 */
    {0x1FU, 0x10U, 0x10U, 0x1EU, 0x01U, 0x01U, 0x1EU}, /* 5 */
    {0x0EU, 0x10U, 0x10U, 0x1EU, 0x11U, 0x11U, 0x0EU}, /* 6 */
    {0x1FU, 0x01U, 0x02U, 0x04U, 0x08U, 0x08U, 0x08U}, /* 7 */
    {0x0EU, 0x11U, 0x11U, 0x0EU, 0x11U, 0x11U, 0x0EU}, /* 8 */
    {0x0EU, 0x11U, 0x11U, 0x0FU, 0x01U, 0x01U, 0x0EU}, /* 9 */
    {0x0EU, 0x11U, 0x11U, 0x1FU, 0x11U, 0x11U, 0x11U}, /* A */
    {0x1EU, 0x11U, 0x11U, 0x1EU, 0x11U, 0x11U, 0x1EU}, /* B */
    {0x0FU, 0x10U, 0x10U, 0x10U, 0x10U, 0x10U, 0x0FU}, /* C */
    {0x1EU, 0x11U, 0x11U, 0x11U, 0x11U, 0x11U, 0x1EU}, /* D */
    {0x1FU, 0x10U, 0x10U, 0x1EU, 0x10U, 0x10U, 0x1FU}, /* E */
    {0x1FU, 0x10U, 0x10U, 0x1EU, 0x10U, 0x10U, 0x10U}, /* F */
    {0x0FU, 0x10U, 0x10U, 0x17U, 0x11U, 0x11U, 0x0EU}, /* G */
    {0x11U, 0x11U, 0x11U, 0x1FU, 0x11U, 0x11U, 0x11U}, /* H */
    {0x0EU, 0x04U, 0x04U, 0x04U, 0x04U, 0x04U, 0x0EU}, /* I */
    {0x01U, 0x01U, 0x01U, 0x01U, 0x11U, 0x11U, 0x0EU}, /* J */
    {0x11U, 0x12U, 0x14U, 0x18U, 0x14U, 0x12U, 0x11U}, /* K */
    {0x10U, 0x10U, 0x10U, 0x10U, 0x10U, 0x10U, 0x1FU}, /* L */
    {0x11U, 0x1BU, 0x15U, 0x15U, 0x11U, 0x11U, 0x11U}, /* M */
    {0x11U, 0x19U, 0x15U, 0x13U, 0x11U, 0x11U, 0x11U}, /* N */
    {0x0EU, 0x11U, 0x11U, 0x11U, 0x11U, 0x11U, 0x0EU}, /* O */
    {0x1EU, 0x11U, 0x11U, 0x1EU, 0x10U, 0x10U, 0x10U}, /* P */
    {0x0EU, 0x11U, 0x11U, 0x11U, 0x15U, 0x12U, 0x0DU}, /* Q */
    {0x1EU, 0x11U, 0x11U, 0x1EU, 0x14U, 0x12U, 0x11U}, /* R */
    {0x0FU, 0x10U, 0x10U, 0x0EU, 0x01U, 0x01U, 0x1EU}, /* S */
    {0x1FU, 0x04U, 0x04U, 0x04U, 0x04U, 0x04U, 0x04U}, /* T */
    {0x11U, 0x11U, 0x11U, 0x11U, 0x11U, 0x11U, 0x0EU}, /* U */
    {0x11U, 0x11U, 0x11U, 0x11U, 0x0AU, 0x0AU, 0x04U}, /* V */
    {0x11U, 0x11U, 0x11U, 0x15U, 0x15U, 0x1BU, 0x11U}, /* W */
    {0x11U, 0x11U, 0x0AU, 0x04U, 0x0AU, 0x11U, 0x11U}, /* X */
    {0x11U, 0x11U, 0x0AU, 0x04U, 0x04U, 0x04U, 0x04U}, /* Y */
    {0x1FU, 0x01U, 0x02U, 0x04U, 0x08U, 0x10U, 0x1FU}, /* Z */
    {0x19U, 0x1AU, 0x04U, 0x08U, 0x16U, 0x06U, 0x00U}  /* % */
  };

  if ((character >= '0') && (character <= '9'))
  {
    return glyphs[(uint32_t)(character - '0')];
  }
  if ((character >= 'a') && (character <= 'z'))
  {
    character = (char)(character - ('a' - 'A'));
  }
  if ((character >= 'A') && (character <= 'Z'))
  {
    return glyphs[10U + (uint32_t)(character - 'A')];
  }
  if (character == '%')
  {
    return glyphs[36];
  }
  return NULL;
}

/**
  * @brief  Fill one clipped RGB565 rectangle.
  * @retval None
  */
static void app_threadx_gui_yolo_fill_rect(uint16_t *frame,
                                           uint16_t frame_width,
                                           uint16_t frame_height,
                                           uint16_t x,
                                           uint16_t y,
                                           uint16_t width,
                                           uint16_t height,
                                           uint16_t color)
{
  uint16_t row;

  if ((frame == NULL) || (x >= frame_width) || (y >= frame_height))
  {
    return;
  }
  if (((uint32_t)x + width) > frame_width)
  {
    width = (uint16_t)(frame_width - x);
  }
  if (((uint32_t)y + height) > frame_height)
  {
    height = (uint16_t)(frame_height - y);
  }
  for (row = 0U; row < height; row++)
  {
    uint16_t column;
    uint32_t row_offset = ((uint32_t)y + row) * frame_width;

    for (column = 0U; column < width; column++)
    {
      frame[row_offset + x + column] = color;
    }
  }
}

/**
  * @brief  Draw compact ASCII text into an RGB565 frame.
  * @retval None
  */
static void app_threadx_gui_yolo_draw_text(uint16_t *frame,
                                           uint16_t frame_width,
                                           uint16_t frame_height,
                                           uint16_t x,
                                           uint16_t y,
                                           const char *text,
                                           uint16_t color,
                                           uint8_t scale)
{
  uint16_t cursor_x = x;

  if ((frame == NULL) || (text == NULL) || (scale == 0U))
  {
    return;
  }
  while ((*text != '\0') && (cursor_x < frame_width))
  {
    const uint8_t *glyph = app_threadx_gui_yolo_glyph5x7(*text);

    if (glyph != NULL)
    {
      uint8_t row;

      for (row = 0U; row < 7U; row++)
      {
        uint8_t column;

        for (column = 0U; column < 5U; column++)
        {
          if ((glyph[row] & (uint8_t)(1U << (4U - column))) != 0U)
          {
            app_threadx_gui_yolo_fill_rect(frame,
                                           frame_width,
                                           frame_height,
                                           (uint16_t)(cursor_x + (uint16_t)column * scale),
                                           (uint16_t)(y + (uint16_t)row * scale),
                                           scale,
                                           scale,
                                           color);
          }
        }
      }
    }
    cursor_x = (uint16_t)(cursor_x + (6U * scale));
    text++;
  }
}

/**
  * @brief  Composite visible-light YOLO rectangles into one RGB565 frame.
  * @param  frame Destination RGB565 frame.
  * @param  frame_width Destination width.
  * @param  frame_height Destination height.
  * @param  result_ptr Latest YOLO result in 640x480 canvas coordinates.
  * @retval None
  */
static void app_threadx_gui_draw_yolov8n_boxes_rgb565(uint16_t *frame,
                                                       uint16_t frame_width,
                                                       uint16_t frame_height,
                                                       const yolov8n_result_t *result_ptr)
{
  static const uint16_t class_colors[YOLOV8N_CLASS_COUNT] =
  {
    0xFFE0U, /* capacitor: yellow */
    0x07FFU, /* resistor: cyan */
    0xF81FU, /* ic: magenta */
    0xFD20U, /* connector: orange */
    0x07E0U, /* diode: green */
    0xF800U, /* transistor: red */
    0xFFFFU, /* led: white */
    0x001FU, /* inductor: blue */
    0xAFE5U  /* switch: light green */
  };
  uint32_t detection_index;
  uint8_t text_scale;
  char status_text[32];

  if ((frame == NULL) || (frame_width == 0U) || (frame_height == 0U) ||
      (result_ptr == NULL) || (result_ptr->valid == 0U))
  {
    return;
  }

  text_scale = (frame_width >= CFG_GUI_FULLSCREEN_WIDTH) ? 2U : 1U;
  (void)snprintf(status_text,
                 sizeof(status_text),
                 "YOLO %lums N%u/R%u",
                 (unsigned long)result_ptr->inference_time_ms,
                 (unsigned int)g_yolov8n_npu_clock_mhz,
                 (unsigned int)g_yolov8n_npuram_clock_mhz);
  {
    uint16_t status_width =
        (uint16_t)(((uint16_t)strlen(status_text) * 6U * text_scale) + 4U);
    uint16_t status_height = (uint16_t)((7U * text_scale) + 4U);

    app_threadx_gui_yolo_fill_rect(frame,
                                   frame_width,
                                   frame_height,
                                   3U,
                                   3U,
                                   status_width,
                                   status_height,
                                   0x0000U);
    app_threadx_gui_yolo_draw_text(frame,
                                   frame_width,
                                   frame_height,
                                   5U,
                                   5U,
                                   status_text,
                                   0xFFFFU,
                                   text_scale);
  }

  for (detection_index = 0U;
       (detection_index < result_ptr->detection_count) &&
       (detection_index < YOLOV8N_MAX_DETECTIONS);
       detection_index++)
  {
    const yolov8n_detection_t *detection = &result_ptr->detections[detection_index];
    uint16_t x_min;
    uint16_t y_min;
    uint16_t x_max;
    uint16_t y_max;
    uint16_t color;
    char label_text[32];
    uint16_t label_width;
    uint16_t label_height;
    uint16_t label_x;
    uint16_t label_y;

    if ((detection->valid == 0U) || (detection->class_id >= YOLOV8N_CLASS_COUNT))
    {
      continue;
    }

    x_min = (uint16_t)(((uint32_t)detection->x_min * frame_width) / YOLOV8N_CANVAS_WIDTH);
    y_min = (uint16_t)(((uint32_t)detection->y_min * frame_height) / YOLOV8N_CANVAS_HEIGHT);
    x_max = (uint16_t)(((uint32_t)detection->x_max * frame_width) / YOLOV8N_CANVAS_WIDTH);
    y_max = (uint16_t)(((uint32_t)detection->y_max * frame_height) / YOLOV8N_CANVAS_HEIGHT);
    color = class_colors[detection->class_id];

    if (x_max >= frame_width)
    {
      x_max = (uint16_t)(frame_width - 1U);
    }
    if (y_max >= frame_height)
    {
      y_max = (uint16_t)(frame_height - 1U);
    }
    if ((x_max <= x_min) || (y_max <= y_min))
    {
      continue;
    }

    {
      uint16_t x;
      uint16_t y;

      for (x = x_min; x <= x_max; x++)
      {
        frame[((uint32_t)y_min * frame_width) + x] = color;
        frame[((uint32_t)y_max * frame_width) + x] = color;
      }
      for (y = y_min; y <= y_max; y++)
      {
        frame[((uint32_t)y * frame_width) + x_min] = color;
        frame[((uint32_t)y * frame_width) + x_max] = color;
      }
    }

    (void)snprintf(label_text,
                   sizeof(label_text),
                   "%s %u%%",
                   yolov8n_runtime_class_name(detection->class_id),
                   (unsigned int)((detection->confidence_permille + 5U) / 10U));
    label_width = (uint16_t)(((uint16_t)strlen(label_text) * 6U * text_scale) + 4U);
    label_height = (uint16_t)((7U * text_scale) + 4U);
    label_x = x_min;
    if (((uint32_t)label_x + label_width) > frame_width)
    {
      label_x = (label_width < frame_width) ? (uint16_t)(frame_width - label_width) : 0U;
    }
    label_y = (y_min > label_height) ? (uint16_t)(y_min - label_height) :
              ((y_min + label_height) < frame_height) ? y_min :
              (uint16_t)(frame_height - label_height);
    app_threadx_gui_yolo_fill_rect(frame,
                                   frame_width,
                                   frame_height,
                                   label_x,
                                   label_y,
                                   label_width,
                                   label_height,
                                   0x0000U);
    app_threadx_gui_yolo_draw_text(frame,
                                   frame_width,
                                   frame_height,
                                   (uint16_t)(label_x + 2U),
                                   (uint16_t)(label_y + 2U),
                                   label_text,
                                   color,
                                   text_scale);
  }
}

/**
  * @brief  Thermal rendering thread entry.
  * @param  thread_input Unused thread input parameter.
  * @retval None
  */
static VOID app_threadx_thermal_thread_entry(ULONG thread_input)
{
  ir_error_t start_status;

  TX_PARAMETER_NOT_USED(thread_input);

  for (;;)
  {
    start_status = tiny1c_thermal_app_start();
    g_tiny1c_start_status = (int32_t)start_status;
    if (start_status == IR_SUCCESS)
    {
      break;
    }

    g_tiny1c_app_started = 0U;
    tx_thread_sleep(TX_TIMER_TICKS_PER_SECOND);
  }

  {
    float probe_temp_c = 0.0f;

    (void)app_threadx_libirtemp_temp_correct(0.95f, 16384U, 25.0f, 30.0f, &probe_temp_c);
    g_libirtemp_probe_sink_c = probe_temp_c;
  }

  g_tiny1c_app_started = 1U;

  for (;;)
  {
    tiny1c_thermal_app_process();
    tx_thread_sleep(1U);
  }
}

/**
  * @brief  Publish calibrated frame extrema to the GUI cache at a fixed rate.
  * @param  thread_input Unused thread input parameter.
  * @retval None
  */
static VOID app_threadx_extrema_update_thread_entry(ULONG thread_input)
{
  TX_PARAMETER_NOT_USED(thread_input);

  for (;;)
  {
    if (g_tiny1c_app_started != 0U)
    {
      tiny1c_thermal_extrema_t extrema;

      if (tiny1c_thermal_app_get_frame_extrema(&extrema) != 0U)
      {
        g_extrema_cache_valid = 0U;
        __DMB();
        g_extrema_cache_max_temp14 = extrema.max_temp14;
        g_extrema_cache_min_temp14 = extrema.min_temp14;
        g_extrema_cache_max_temp_x = extrema.max_temp_x;
        g_extrema_cache_max_temp_y = extrema.max_temp_y;
        g_extrema_cache_min_temp_x = extrema.min_temp_x;
        g_extrema_cache_min_temp_y = extrema.min_temp_y;
        __DMB();
        g_extrema_cache_valid = 1U;

        if (extrema.center_temp14 != 0U)
        {
          tiny1c_thermal_app_set_center_temp_centi_c(
              app_threadx_temp14_to_compensated_centi_celsius(extrema.center_temp14));
        }
      }
    }

    tx_thread_sleep((CFG_EXTREMA_UPDATE_PERIOD_TICKS > 0U) ? CFG_EXTREMA_UPDATE_PERIOD_TICKS : 1U);
  }
}

/**
  * @brief  Low-priority battery polling thread entry.
  * @param  thread_input Unused thread input parameter.
  * @retval None
  */
static VOID app_threadx_battery_thread_entry(ULONG thread_input)
{
  uint8_t battery_initialized = 0U;

  TX_PARAMETER_NOT_USED(thread_input);

  (void)memset(&g_battery_device, 0, sizeof(g_battery_device));

  for (;;)
  {
    HAL_StatusTypeDef hal_status = HAL_ERROR;

    if (app_i2c4_bus_lock() == TX_SUCCESS)
    {
      if (battery_initialized == 0U)
      {
        hal_status = BQ27441_Init(&g_battery_device,
                                  &hi2c4,
                                  BQ27441_DEFAULT_ADDR,
                                  CFG_BATTERY_I2C_TIMEOUT_MS);
        if (hal_status == HAL_OK)
        {
          battery_initialized = 1U;
          hal_status = BQ27441_Update(&g_battery_device);
        }
      }
      else
      {
        hal_status = BQ27441_Update(&g_battery_device);
      }

      app_i2c4_bus_unlock();
    }

    if (hal_status == HAL_OK)
    {
      g_battery_cache_percent = g_battery_device.soc;
      g_battery_cache_charge_state = (uint8_t)g_battery_device.charge_status;
      g_battery_cache_valid = 1U;
    }
    else if (battery_initialized == 0U)
    {
      g_battery_cache_valid = 0U;
    }

    tx_thread_sleep((CFG_BATTERY_POLL_PERIOD_TICKS > 0U) ? CFG_BATTERY_POLL_PERIOD_TICKS : 1U);
  }
}

/**
  * @brief  Restore the Pipe1 RAW10-to-RGB565 configuration after a CSI fault.
  * @retval int32_t APP_CAMERA_IMX219_OK or APP_CAMERA_IMX219_ERROR_DCMIPP.
  */
static int32_t app_threadx_imx219_reconfigure_dcmipp(uint32_t phy_bitrate)
{
  DCMIPP_CSI_PIPE_ConfTypeDef csi_pipe_config =
  {
    .DataTypeMode = DCMIPP_DTMODE_DTIDA,
    .DataTypeIDA = DCMIPP_DT_RAW10,
    .DataTypeIDB = DCMIPP_DT_RAW10,
  };
  DCMIPP_CSI_ConfTypeDef csi_config =
  {
    .PHYBitrate = phy_bitrate,
    .DataLaneMapping = DCMIPP_CSI_PHYSICAL_DATA_LANES,
    .NumberOfLanes = DCMIPP_CSI_TWO_DATA_LANES,
  };
  DCMIPP_CSI_VCFilteringConfTypeDef vc_filter_config =
  {
    .DataTypeNB = 1U,
    .DataTypeClass = {DCMIPP_DT_RAW10},
    .DataTypeFormat = {DCMIPP_CSI_DT_BPP10},
  };
  DCMIPP_PipeConfTypeDef pipe_config =
  {
    .FrameRate = DCMIPP_FRAME_RATE_ALL,
    .PixelPipePitch = CFG_IMX219_FRAME_WIDTH * sizeof(uint16_t),
    .PixelPackerFormat = DCMIPP_PIXEL_PACKER_FORMAT_RGB565_1,
  };
  DCMIPP_DownsizeTypeDef downsize_config =
  {
    .VSize = CFG_IMX219_FRAME_HEIGHT,
    .HSize = CFG_IMX219_FRAME_WIDTH,
    .VRatio = APP_IMX219_DOWNSIZE_V_RATIO,
    .HRatio = APP_IMX219_DOWNSIZE_H_RATIO,
    .VDivFactor = APP_IMX219_DOWNSIZE_V_DIV_FACTOR,
    .HDivFactor = APP_IMX219_DOWNSIZE_H_DIV_FACTOR,
  };
  DCMIPP_RawBayer2RGBConfTypeDef raw_bayer_config =
  {
    .VLineStrength = DCMIPP_RAWBAYER_ALGO_STRENGTH_8,
    .HLineStrength = DCMIPP_RAWBAYER_ALGO_STRENGTH_8,
    .RawBayerType = DCMIPP_RAWBAYER_RGGB,
    .PeakStrength = DCMIPP_RAWBAYER_ALGO_STRENGTH_8,
    .EdgeStrength = DCMIPP_RAWBAYER_ALGO_STRENGTH_8,
  };
  int32_t status = APP_CAMERA_IMX219_ERROR_DCMIPP;

  /*
   * DCMIPP must be initialized only after SystemIsolation_Config().  The
   * previous startup called MX_DCMIPP_Init() before RIF setup, then reset CSI
   * and called HAL_DCMIPP_Init() again while the handle was still READY.  That
   * left D-PHY bring-up dependent on retained peripheral state.  Match the
   * working camera reference: fully tear down the receiver before rebuilding
   * the CSI configuration.
   */
  HAL_NVIC_DisableIRQ(CSI_IRQn);
  hdcmipp.Instance = DCMIPP;
  if (hdcmipp.State != HAL_DCMIPP_STATE_RESET)
  {
    (void)HAL_DCMIPP_DeInit(&hdcmipp);
  }
  HAL_NVIC_ClearPendingIRQ(CSI_IRQn);
  g_imx219_last_dcmipp_error = 0U;
  g_imx219_last_csi_error_lane = 0U;
  g_imx219_csi_error_lane_mask = 0U;
  g_imx219_last_csi_error_code = 0U;

  if ((HAL_DCMIPP_Init(&hdcmipp) != HAL_OK) ||
      (HAL_DCMIPP_CSI_SetConfig(&hdcmipp, &csi_config) != HAL_OK) ||
      (HAL_DCMIPP_CSI_SetVCFilteringConfig(&hdcmipp,
                                           DCMIPP_VIRTUAL_CHANNEL0,
                                           &vc_filter_config) != HAL_OK) ||
      (HAL_DCMIPP_CSI_SetVCConfig(&hdcmipp,
                                  DCMIPP_VIRTUAL_CHANNEL0,
                                  DCMIPP_CSI_DT_BPP10) != HAL_OK) ||
       (HAL_DCMIPP_CSI_PIPE_SetConfig(&hdcmipp, DCMIPP_PIPE1, &csi_pipe_config) != HAL_OK) ||
       (HAL_DCMIPP_PIPE_SetConfig(&hdcmipp, DCMIPP_PIPE1, &pipe_config) != HAL_OK) ||
       (HAL_DCMIPP_PIPE_SetDownsizeConfig(&hdcmipp,
                                          DCMIPP_PIPE1,
                                          &downsize_config) != HAL_OK) ||
       (HAL_DCMIPP_PIPE_EnableDownsize(&hdcmipp, DCMIPP_PIPE1) != HAL_OK) ||
       (HAL_DCMIPP_PIPE_SetISPRawBayer2RGBConfig(&hdcmipp,
                                                 DCMIPP_PIPE1,
                                                 &raw_bayer_config) != HAL_OK) ||
      (HAL_DCMIPP_PIPE_EnableISPRawBayer2RGB(&hdcmipp, DCMIPP_PIPE1) != HAL_OK))
  {
    status = APP_CAMERA_IMX219_ERROR_DCMIPP;
  }
  else
  {
    status = APP_CAMERA_IMX219_OK;
  }

  HAL_NVIC_ClearPendingIRQ(CSI_IRQn);
  HAL_NVIC_EnableIRQ(CSI_IRQn);
  return status;
}

/**
  * @brief  Rebuild Pipe1 and arm the double-buffer receiver at one PHY rate.
  * @param  phy_bitrate HAL DCMIPP_CSI_PHY_BT_xxx selector.
  * @retval int32_t APP_CAMERA_IMX219_OK or the first receiver/stream error.
  */
static int32_t app_threadx_imx219_start_receiver(uint32_t phy_bitrate)
{
  int32_t status;

  status = app_threadx_imx219_reconfigure_dcmipp(phy_bitrate);
  if (status == APP_CAMERA_IMX219_OK)
  {
    status = AppCameraISP_ConfigureIspChain(&hdcmipp, DCMIPP_PIPE1);
  }

  g_imx219_completed_frame_address = 0U;
  g_imx219_last_frame_timestamp_ms = 0U;
  (void)memset(g_imx219_rgb565_frame_a, 0, sizeof(g_imx219_rgb565_frame_a));
  (void)memset(g_imx219_rgb565_frame_b, 0, sizeof(g_imx219_rgb565_frame_b));
  app_threadx_dcache_clean_by_addr(g_imx219_rgb565_frame_a, CFG_IMX219_FRAME_BYTES);
  app_threadx_dcache_clean_by_addr(g_imx219_rgb565_frame_b, CFG_IMX219_FRAME_BYTES);
  app_threadx_dcache_invalidate_by_addr(g_imx219_rgb565_frame_a, CFG_IMX219_FRAME_BYTES);
  app_threadx_dcache_invalidate_by_addr(g_imx219_rgb565_frame_b, CFG_IMX219_FRAME_BYTES);

  if ((status == APP_CAMERA_IMX219_OK) &&
      (HAL_DCMIPP_CSI_PIPE_DoubleBufferStart(&hdcmipp,
                                              DCMIPP_PIPE1,
                                              DCMIPP_VIRTUAL_CHANNEL0,
                                              (uint32_t)g_imx219_rgb565_frame_a,
                                              (uint32_t)g_imx219_rgb565_frame_b,
                                              DCMIPP_MODE_CONTINUOUS) != HAL_OK))
  {
    status = APP_CAMERA_IMX219_ERROR_DCMIPP;
  }
  if (status == APP_CAMERA_IMX219_OK)
  {
    status = AppCameraIMX219_SetStream(1U);
  }
  if (status == APP_CAMERA_IMX219_OK)
  {
    g_imx219_phy_bitrate_mbps =
        (phy_bitrate == DCMIPP_CSI_PHY_BT_450) ? 450U : 0U;
  }

  return status;
}

/**
  * @brief  Stop the sensor and Pipe1 before a bounded restart attempt.
  * @param  sensor_initialized Non-zero after the IMX219 register path was initialized.
  * @retval None
  */
static void app_threadx_imx219_stop_capture(uint8_t sensor_initialized)
{
  if (sensor_initialized != 0U)
  {
    (void)AppCameraIMX219_SetStream(0U);
  }

  if ((hdcmipp.PipeState[DCMIPP_PIPE1] != HAL_DCMIPP_PIPE_STATE_READY) &&
      (hdcmipp.PipeState[DCMIPP_PIPE1] != HAL_DCMIPP_PIPE_STATE_RESET))
  {
    (void)HAL_DCMIPP_CSI_PIPE_Stop(&hdcmipp, DCMIPP_PIPE1, DCMIPP_VIRTUAL_CHANNEL0);
  }

  g_imx219_completed_frame_address = 0U;
  g_imx219_last_frame_timestamp_ms = 0U;
  __DMB();
}

/**
  * @brief  Notify the low-priority IMX219 control loop that Pipe1 completed a frame.
  * @param  None
  * @retval None
  */
void app_imx219_on_frame_event(void)
{
  uint32_t completed_address = HAL_DCMIPP_PIPE_GetMemoryAddress(&hdcmipp,
                                                                DCMIPP_PIPE1,
                                                                DCMIPP_MEMORY_ADDRESS_0);

  if ((completed_address == (uint32_t)g_imx219_rgb565_frame_a) ||
      (completed_address == (uint32_t)g_imx219_rgb565_frame_b))
  {
    g_imx219_completed_frame_address = (uintptr_t)completed_address;
    g_imx219_last_frame_timestamp_ms = HAL_GetTick();
    __DMB();
    g_imx219_runtime_frame_counter++;
  }
  else
  {
    g_imx219_last_dcmipp_error = completed_address;
    g_imx219_dcmipp_error_count++;
    g_imx219_error_count++;
    g_imx219_recovery_reason = APP_CAMERA_IMX219_ERROR_DCMIPP;
    g_imx219_recovery_requested = 1U;
  }
}

/**
  * @brief  Record a DCMIPP fault and request recovery from thread context.
  * @param  error_code HAL DCMIPP error code.
  * @retval None
  */
void app_imx219_on_dcmipp_error(uint32_t error_code)
{
  g_imx219_last_dcmipp_error = error_code;
  g_imx219_dcmipp_error_count++;
  g_imx219_error_count++;
  g_imx219_recovery_reason = APP_CAMERA_IMX219_ERROR_DCMIPP;
  g_imx219_recovery_requested = 1U;
}

/**
  * @brief  Record a CSI line error without restarting a potentially locking link.
  * @param  data_lane CSI data-lane index reported by HAL.
  * @param  error_code HAL CSI error bitmap.
  * @retval None
  */
void app_imx219_on_csi_line_error(uint32_t data_lane, uint32_t error_code)
{
  g_imx219_last_csi_error_lane = data_lane;
  g_imx219_csi_error_lane_mask |= data_lane;
  g_imx219_last_csi_error_code = error_code;
  g_imx219_last_csi_sr1 = READ_REG(CSI->SR1);
  g_imx219_csi_sr1_current = g_imx219_last_csi_sr1;
  g_imx219_csi_line_error_count++;
  g_imx219_error_count++;

  /*
   * A transient SOT/LP synchronization event can occur while IMX219 enters
   * high-speed mode. Keep the receiver running and let the bounded no-frame
   * watchdog decide whether a complete restart is actually required.
   */
}

/**
  * @brief  Bring up IMX219 and run low-rate AE/AWB without blocking Tiny1C controls.
  * @param  thread_input Unused thread input parameter.
  * @retval None
  */
static VOID app_threadx_imx219_thread_entry(ULONG thread_input)
{
  const AppCameraIMX219Config_t camera_config =
  {
    .width = CFG_IMX219_SENSOR_WIDTH,
    .height = CFG_IMX219_SENSOR_HEIGHT,
    .fps = 15U,
    .input_clock_hz = 24000000UL,
  };
  uint32_t frame_counter_last = 0U;
  uint32_t capture_start_ms = 0U;
  uint16_t chip_id = 0U;
  uint8_t dcmipp_initialized = 0U;
  /* The physical-lane0 diagnostic starts directly in the PHY 450 range. */
  uint8_t phy_fallback_attempted = 1U;

  TX_PARAMETER_NOT_USED(thread_input);

#if ((CFG_TINY1C_CAPTURE_ONLY_DIAGNOSTIC != 0U) || \
     (CFG_TINY1C_REPAIR_DIAGNOSTIC != 0U))
  /*
   * Keep CSI/IMX219 completely quiet in the Tiny1C first-frame isolation
   * image, so CSI recovery IRQs cannot be mistaken for a thermal freeze.
   */
  for (;;)
  {
    tx_thread_sleep(TX_TIMER_TICKS_PER_SECOND);
  }
#endif

  tx_thread_sleep((CFG_IMX219_STARTUP_DELAY_MS * TX_TIMER_TICKS_PER_SECOND + 999U) / 1000U);

  for (;;)
  {
    AppCameraISPStats_t stats;
    int32_t status;

    if (g_imx219_runtime_status != APP_CAMERA_IMX219_OK)
    {
      g_imx219_recovery_requested = 0U;
      status = AppCameraIMX219_Init(&camera_config, &chip_id);
      g_imx219_runtime_chip_id = chip_id;
      if (status == APP_CAMERA_IMX219_OK)
      {
        /*
         * Initialize the CSI receiver only after SystemIsolation_Config() has
         * granted DCMIPP/CSI access and the sensor is powered/configured in
         * standby. This avoids arming D-PHY against an unpowered clock lane.
         * Tiny1C uses the independent DCMI/GPDMA path and is not affected.
         */
        if (dcmipp_initialized == 0U)
        {
          MX_DCMIPP_Init();
          dcmipp_initialized = 1U;
        }
        status = AppCameraISP_ConfigureIspChain(&hdcmipp, DCMIPP_PIPE1);
      }
      g_imx219_completed_frame_address = 0U;
      g_imx219_runtime_frame_counter = 0U;
      g_imx219_last_csi_sr1 = 0U;
      g_imx219_csi_sr1_current = 0U;
      (void)memset(g_imx219_rgb565_frame_a, 0, sizeof(g_imx219_rgb565_frame_a));
      (void)memset(g_imx219_rgb565_frame_b, 0, sizeof(g_imx219_rgb565_frame_b));
      app_threadx_dcache_clean_by_addr(g_imx219_rgb565_frame_a, CFG_IMX219_FRAME_BYTES);
      app_threadx_dcache_clean_by_addr(g_imx219_rgb565_frame_b, CFG_IMX219_FRAME_BYTES);
      if ((status == APP_CAMERA_IMX219_OK) &&
          (HAL_DCMIPP_CSI_PIPE_DoubleBufferStart(&hdcmipp,
                                                  DCMIPP_PIPE1,
                                                  DCMIPP_VIRTUAL_CHANNEL0,
                                                  (uint32_t)g_imx219_rgb565_frame_a,
                                                  (uint32_t)g_imx219_rgb565_frame_b,
                                                  DCMIPP_MODE_CONTINUOUS) != HAL_OK))
      {
        status = APP_CAMERA_IMX219_ERROR_DCMIPP;
      }
      if (status == APP_CAMERA_IMX219_OK)
      {
        status = AppCameraIMX219_SetStream(1U);
      }

      g_imx219_runtime_status = status;
      if (status != APP_CAMERA_IMX219_OK)
      {
        tx_thread_sleep((CFG_IMX219_RETRY_DELAY_MS * TX_TIMER_TICKS_PER_SECOND + 999U) / 1000U);
        continue;
      }
      g_imx219_phy_bitrate_mbps = 450U;
      capture_start_ms = HAL_GetTick();
      frame_counter_last = g_imx219_runtime_frame_counter;
    }

    g_imx219_csi_sr1_current = READ_REG(CSI->SR1);

    /*
     * This diagnostic uses physical CSI data lane0 at about 456 Mbit/s with
     * the Synopsys D-PHY 450 range. Keep the old one-shot branch disabled; it
     * remains only as a bounded recovery hook and never touches the
     * independent Tiny1C DCMI/GPDMA path.
     */
    if ((phy_fallback_attempted == 0U) &&
        (g_imx219_runtime_frame_counter == 0U) &&
        (g_imx219_csi_line_error_count != 0U) &&
        (capture_start_ms != 0U) &&
        ((HAL_GetTick() - capture_start_ms) >= CFG_IMX219_PHY_FALLBACK_DELAY_MS))
    {
      phy_fallback_attempted = 1U;
      g_imx219_recovery_count++;
      app_threadx_imx219_stop_capture(1U);
      g_imx219_last_csi_sr1 = 0U;
      g_imx219_csi_sr1_current = 0U;
      status = app_threadx_imx219_start_receiver(DCMIPP_CSI_PHY_BT_450);
      g_imx219_runtime_status = status;
      capture_start_ms = HAL_GetTick();
      frame_counter_last = g_imx219_runtime_frame_counter;

      if (status != APP_CAMERA_IMX219_OK)
      {
        tx_thread_sleep((CFG_IMX219_RETRY_DELAY_MS * TX_TIMER_TICKS_PER_SECOND + 999U) / 1000U);
      }
      continue;
    }

    if (g_imx219_recovery_requested != 0U)
    {
      g_imx219_runtime_status = g_imx219_recovery_reason;
      g_imx219_recovery_count++;
      tx_thread_sleep((CFG_IMX219_RETRY_DELAY_MS * TX_TIMER_TICKS_PER_SECOND + 999U) / 1000U);
      continue;
    }

    if (g_imx219_runtime_frame_counter != frame_counter_last)
    {
      const uint16_t *completed_frame;

      frame_counter_last = g_imx219_runtime_frame_counter;
      completed_frame = app_threadx_imx219_get_completed_frame();
      if (completed_frame != NULL)
      {
        app_threadx_dcache_invalidate_by_addr((void *)completed_frame, CFG_IMX219_FRAME_BYTES);
        AppCameraISP_SampleRgb565(completed_frame,
                                  CFG_IMX219_FRAME_WIDTH,
                                  CFG_IMX219_FRAME_HEIGHT,
                                  CFG_IMX219_FRAME_WIDTH * sizeof(uint16_t),
                                  &stats);
        AppCameraISP_RunAutoExposure(stats.luma_avg);
        AppCameraISP_RunAutoWhiteBalance(&hdcmipp,
                                         DCMIPP_PIPE1,
                                         stats.r_avg8,
                                         stats.g_avg8,
                                         stats.b_avg8);
      }
    }

    tx_thread_sleep((CFG_IMX219_CONTROL_PERIOD_MS * TX_TIMER_TICKS_PER_SECOND + 999U) / 1000U);
  }
}

/**
  * @brief  Build native-resolution dual-camera frames outside the GUI thread.
  * @param  thread_input Unused thread input parameter.
  * @retval None
  */
static VOID app_threadx_fusion_thread_entry(ULONG thread_input)
{
  uint32_t thermal_frame_counter_last = 0U;
  uint32_t visible_frame_counter_last = 0U;
  uint32_t render_generation_last = 0U;

  TX_PARAMETER_NOT_USED(thread_input);

  for (;;)
  {
    uint32_t thermal_frame_counter_now = tiny1c_thermal_app_get_frame_counter();
    uint32_t visible_frame_counter_now = g_imx219_runtime_frame_counter;
    uint32_t render_generation_now = g_camera_render_generation;
    uint8_t build_needed = 0U;

    if ((g_camera_view_mode == APP_CAMERA_VIEW_FUSION) &&
        (thermal_frame_counter_now != 0U))
    {
      if (render_generation_now != render_generation_last)
      {
        build_needed = 1U;
      }
      else if ((visible_frame_counter_now != 0U) &&
               (visible_frame_counter_now != visible_frame_counter_last))
      {
        build_needed = 1U;
      }
      else if ((visible_frame_counter_now == 0U) &&
               (thermal_frame_counter_now != thermal_frame_counter_last))
      {
        build_needed = 1U;
      }
    }

    thermal_frame_counter_last = thermal_frame_counter_now;
    visible_frame_counter_last = visible_frame_counter_now;
    render_generation_last = render_generation_now;

    if (build_needed != 0U)
    {
      uint16_t *dest_frame =
          (g_fusion_completed_frame_address == (uintptr_t)g_fusion_rgb565_frame_a) ?
          g_fusion_rgb565_frame_b : g_fusion_rgb565_frame_a;

      if (app_threadx_fusion_build_native_frame(dest_frame) != 0U)
      {
        __DMB();
        g_fusion_completed_frame_address = (uintptr_t)dest_frame;
        __DMB();
        g_fusion_frame_counter++;
      }
    }

    tx_thread_sleep(1U);
  }
}

/**
  * @brief  Run visible-light YOLOv8n inference outside camera and GUI threads.
  * @param  thread_input Unused thread input parameter.
  * @retval None
  */
static VOID app_threadx_yolov8n_thread_entry(ULONG thread_input)
{
  uint32_t frame_counter_last = 0U;
  uint32_t inference_tick_last = 0U;

  TX_PARAMETER_NOT_USED(thread_input);
  g_yolov8n_npu_clock_mhz =
      (uint16_t)(HAL_RCC_GetNPUClockFreq() / 1000000U);
  g_yolov8n_npuram_clock_mhz =
      (uint16_t)(HAL_RCC_GetNPURAMSClockFreq() / 1000000U);

  for (;;)
  {
    uint32_t frame_counter_now = g_imx219_runtime_frame_counter;
    uint32_t now_ms = HAL_GetTick();

    if ((app_yolov8n_is_enabled() != 0U) &&
        (g_camera_view_mode != APP_CAMERA_VIEW_THERMAL) &&
        (g_imx219_runtime_status == APP_CAMERA_IMX219_OK) &&
        (frame_counter_now != 0U) &&
        (frame_counter_now != frame_counter_last) &&
        ((now_ms - inference_tick_last) >= CFG_YOLOV8N_MIN_INTERVAL_MS))
    {
      const uint16_t *visible_frame = app_threadx_imx219_get_completed_frame();

      if (visible_frame != NULL)
      {
        app_camera_alignment_t alignment;
        yolov8n_view_transform_t transform;
        yolov8n_result_t result;
        yolov8n_status_t status;
        uint32_t uart_drain_start_ms;

        /*
         * Rate-limit start-to-start, not completion-to-next-start.  Recording
         * this before cache maintenance and preprocessing avoids adding an
         * artificial idle period after every completed inference.
         */
        inference_tick_last = now_ms;
        app_camera_alignment_get(&alignment);
        transform.offset_x = alignment.offset_x;
        transform.offset_y = alignment.offset_y;
        transform.scale_permille = alignment.scale_permille;
        transform.rotation_quadrants = alignment.rotation_quadrants;
        transform.flip_horizontal = alignment.flip_horizontal;
        transform.flip_vertical = alignment.flip_vertical;

        /*
         * A 128x96 TEMP14 packet occupies USART1 for about 41 ms at 6 Mbit/s.
         * Do not overlap that long GPDMA AXI stream with the Neural-ART epoch
         * window.  The UART thread may still send one packet between
         * inferences, while AI-off operation keeps the configured 15 fps.
         */
        if (tx_mutex_get(&g_uart_ai_schedule_mutex, TX_WAIT_FOREVER) == TX_SUCCESS)
        {
          g_yolov8n_inference_active = 1U;
          __DMB();
          tx_mutex_put(&g_uart_ai_schedule_mutex);
        }

        uart_drain_start_ms = HAL_GetTick();
        while ((g_uart_stream_tx_busy != 0U) &&
               ((HAL_GetTick() - uart_drain_start_ms) < CFG_UART_AI_DRAIN_TIMEOUT_MS))
        {
          tx_thread_sleep(1U);
        }

        app_threadx_dcache_invalidate_by_addr((void *)visible_frame, CFG_IMX219_FRAME_BYTES);
        status = yolov8n_runtime_run_rgb565(visible_frame,
                                            CFG_IMX219_FRAME_WIDTH,
                                            CFG_IMX219_FRAME_HEIGHT,
                                            &transform,
                                            frame_counter_now,
                                            &result);

        if (tx_mutex_get(&g_uart_ai_schedule_mutex, TX_WAIT_FOREVER) == TX_SUCCESS)
        {
          __DMB();
          g_yolov8n_inference_active = 0U;
          tx_mutex_put(&g_uart_ai_schedule_mutex);
        }

        if (tx_mutex_get(&g_yolov8n_mutex, TX_WAIT_FOREVER) == TX_SUCCESS)
        {
          g_yolov8n_status = status;
          if (status == YOLOV8N_STATUS_OK)
          {
            g_yolov8n_result = result;
            g_yolov8n_model_ready = 1U;
          }
          else
          {
            memset(&g_yolov8n_result, 0, sizeof(g_yolov8n_result));
            g_yolov8n_model_ready = 0U;
          }
          tx_mutex_put(&g_yolov8n_mutex);
        }

        frame_counter_last = frame_counter_now;
      }
    }

    tx_thread_sleep(2U);
  }
}

/**
  * @brief  GUI rendering thread entry.
  * @param  thread_input Unused thread input parameter.
  * @retval None
  */
static VOID app_threadx_gui_thread_entry(ULONG thread_input)
{
  uint32_t thermal_frame_counter_last = 0U;
  uint32_t visible_frame_counter_last = 0U;
  uint32_t fusion_frame_counter_last = 0U;
  uint32_t render_generation_last = 0U;
  uint32_t overlay_update_tick_last = 0U;

  TX_PARAMETER_NOT_USED(thread_input);

  rgblcd_init();
  lv_init();
  lv_port_disp_init();
  lv_port_indev_init();
  setup_ui(&guider_ui);
  events_init(&guider_ui);
  custom_init(&guider_ui);
  lv_obj_invalidate(lv_scr_act());
  lv_refr_now(NULL);

  g_gui_preview_img_dsc.header.cf = LV_IMG_CF_TRUE_COLOR;
  g_gui_preview_img_dsc.header.always_zero = 0U;
  app_threadx_gui_render_camera_frame(g_gui_preview_rgb565_frame,
                                      CFG_GUI_PREVIEW_WIDTH,
                                      CFG_GUI_PREVIEW_HEIGHT);
  g_gui_preview_img_dsc.header.w = CFG_GUI_PREVIEW_WIDTH;
  g_gui_preview_img_dsc.header.h = CFG_GUI_PREVIEW_HEIGHT;
  g_gui_preview_img_dsc.data_size = CFG_GUI_PREVIEW_WIDTH * CFG_GUI_PREVIEW_HEIGHT * sizeof(uint16_t);
  g_gui_preview_img_dsc.data = (const uint8_t *)g_gui_preview_rgb565_frame;
  lv_img_set_src(guider_ui.WidgetsDemo_preview_img, &g_gui_preview_img_dsc);

  g_gui_fullscreen_img_dsc.header.cf = LV_IMG_CF_TRUE_COLOR;
  g_gui_fullscreen_img_dsc.header.always_zero = 0U;
  g_gui_fullscreen_img_dsc.header.w = CFG_GUI_FULLSCREEN_WIDTH;
  g_gui_fullscreen_img_dsc.header.h = CFG_GUI_FULLSCREEN_HEIGHT;
  g_gui_fullscreen_img_dsc.data_size = CFG_GUI_FULLSCREEN_WIDTH * CFG_GUI_FULLSCREEN_HEIGHT * sizeof(uint16_t);
  g_gui_fullscreen_img_dsc.data = (const uint8_t *)g_gui_fullscreen_rgb565_frame;
  lv_img_set_src(guider_ui.WidgetsDemo_fullscreen_preview_img, &g_gui_fullscreen_img_dsc);

  for (;;)
  {
    uint32_t thermal_frame_counter_now;
    uint32_t visible_frame_counter_now;
    uint32_t fusion_frame_counter_now;
    uint32_t render_generation_now;
    uint32_t now_ms;
    yolov8n_result_t yolo_draw_result;
    char time_text[16];
    char battery_text[16];
    char ai_text[24];
    uint32_t seconds;
    uint8_t abnormal_detected = 0U;

    app_camera_view_mode_t camera_mode = g_camera_view_mode;
    uint8_t render_needed = 0U;

    thermal_frame_counter_now = tiny1c_thermal_app_get_frame_counter();
    visible_frame_counter_now = g_imx219_runtime_frame_counter;
    fusion_frame_counter_now = g_fusion_frame_counter;
    render_generation_now = g_camera_render_generation;

    if (render_generation_now != render_generation_last)
    {
      render_needed = 1U;
    }
    else if ((camera_mode == APP_CAMERA_VIEW_THERMAL) &&
             (thermal_frame_counter_now != 0U) &&
             (thermal_frame_counter_now != thermal_frame_counter_last))
    {
      render_needed = 1U;
    }
    else if ((camera_mode == APP_CAMERA_VIEW_VISIBLE) &&
             (visible_frame_counter_now != 0U) &&
             (visible_frame_counter_now != visible_frame_counter_last))
    {
      render_needed = 1U;
    }
    else if ((camera_mode == APP_CAMERA_VIEW_FUSION) &&
             (fusion_frame_counter_now != 0U) &&
             (fusion_frame_counter_now != fusion_frame_counter_last))
    {
      render_needed = 1U;
    }

    thermal_frame_counter_last = thermal_frame_counter_now;
    visible_frame_counter_last = visible_frame_counter_now;
    fusion_frame_counter_last = fusion_frame_counter_now;
    render_generation_last = render_generation_now;

    if (render_needed != 0U)
    {
      uint8_t yolo_draw_result_valid =
          app_threadx_yolov8n_get_result_snapshot(&yolo_draw_result);

      if (thermal_gui_is_fullscreen_active() != 0U)
      {
        app_threadx_gui_update_fullscreen_image();
        if ((camera_mode != APP_CAMERA_VIEW_THERMAL) && (yolo_draw_result_valid != 0U))
        {
          app_threadx_gui_draw_yolov8n_boxes_rgb565(g_gui_fullscreen_rgb565_frame,
                                                     CFG_GUI_FULLSCREEN_WIDTH,
                                                     CFG_GUI_FULLSCREEN_HEIGHT,
                                                     &yolo_draw_result);
        }
        lv_obj_invalidate(guider_ui.WidgetsDemo_fullscreen_preview_img);
      }
      else
      {
        app_threadx_gui_render_camera_frame(g_gui_preview_rgb565_frame,
                                            CFG_GUI_PREVIEW_WIDTH,
                                            CFG_GUI_PREVIEW_HEIGHT);
        if ((camera_mode != APP_CAMERA_VIEW_THERMAL) && (yolo_draw_result_valid != 0U))
        {
          app_threadx_gui_draw_yolov8n_boxes_rgb565(g_gui_preview_rgb565_frame,
                                                     CFG_GUI_PREVIEW_WIDTH,
                                                     CFG_GUI_PREVIEW_HEIGHT,
                                                     &yolo_draw_result);
        }
        lv_obj_invalidate(guider_ui.WidgetsDemo_preview_img);
      }
    }

    now_ms = HAL_GetTick();
    if ((now_ms - overlay_update_tick_last) >= CFG_GUI_OVERLAY_UPDATE_PERIOD_MS)
    {
      abnormal_detected = app_threadx_gui_update_preview(&guider_ui);
      thermal_gui_auto_snapshot_process(abnormal_detected, now_ms);
      overlay_update_tick_last = now_ms;
    }

    seconds = now_ms / 1000U;
    (void)snprintf(time_text, sizeof(time_text), "%02lu:%02lu",
                   (unsigned long)((seconds / 60U) % 60U),
                   (unsigned long)(seconds % 60U));
    app_threadx_gui_set_badge_text(guider_ui.WidgetsDemo_status_time, time_text);
    app_threadx_gui_format_battery_text(battery_text, sizeof(battery_text));
    app_threadx_gui_set_badge_text(guider_ui.WidgetsDemo_status_power, battery_text);
    app_threadx_gui_format_ai_status_text(ai_text, sizeof(ai_text));
    app_threadx_gui_set_badge_text(guider_ui.WidgetsDemo_status_uart, ai_text);

    lv_timer_handler();
    tx_thread_sleep(5U);
  }
}

/**
  * @brief  Report whether any owner currently holds UART file mode.
  * @retval uint8_t 1 when file mode is active, otherwise 0.
  */
static uint8_t app_threadx_uart_file_mode_active_internal(void)
{
  return (g_uart_file_hold_mask != 0U) ? 1U : 0U;
}

/**
  * @brief  Set one UART file-mode hold bit.
  * @param  hold_mask Owner bit mask.
  * @retval None
  */
static void app_threadx_uart_file_hold_set(uint32_t hold_mask)
{
  app_uart_request_file_mode(hold_mask);
}

/**
  * @brief  Clear one UART file-mode hold bit.
  * @param  hold_mask Owner bit mask.
  * @retval None
  */
static void app_threadx_uart_file_hold_clear(uint32_t hold_mask)
{
  app_uart_release_file_mode(hold_mask);
}

/**
  * @brief  Wait until any in-flight UART DMA transmission completes.
  * @retval None
  */
static void app_threadx_uart_wait_for_tx_idle(void)
{
  while (g_uart_stream_tx_busy != 0U)
  {
    tx_thread_sleep(1U);
  }
}

/**
  * @brief  Send one text response over USART1 using blocking mode.
  * @param  text_ptr Null-terminated ASCII text.
  * @retval UINT HAL/FileX-style status code.
  */
static UINT app_threadx_uart_send_text(const char *text_ptr)
{
  HAL_StatusTypeDef hal_status;
  uint32_t text_length;

  if (text_ptr == NULL)
  {
    return FX_PTR_ERROR;
  }

  text_length = (uint32_t)strlen(text_ptr);
  if (text_length == 0U)
  {
    return FX_SUCCESS;
  }

  app_threadx_uart_wait_for_tx_idle();
  g_uart_stream_tx_busy = 1U;
  hal_status = HAL_UART_Transmit(&huart1, (uint8_t *)(uintptr_t)text_ptr, (uint16_t)text_length, 5000U);
  g_uart_stream_tx_busy = 0U;
  return (hal_status == HAL_OK) ? FX_SUCCESS : FX_IO_ERROR;
}

/**
  * @brief  Format and send one text response over USART1.
  * @param  format_ptr Printf-style format string.
  * @retval UINT HAL/FileX-style status code.
  */
static UINT app_threadx_uart_send_text_fmt(const char *format_ptr, ...)
{
  int text_length;
  va_list args;

  if (format_ptr == NULL)
  {
    return FX_PTR_ERROR;
  }

  va_start(args, format_ptr);
  text_length = vsnprintf((char *)g_uart_command_tx_line, sizeof(g_uart_command_tx_line), format_ptr, args);
  va_end(args);
  if ((text_length < 0) || ((uint32_t)text_length >= sizeof(g_uart_command_tx_line)))
  {
    return FX_BUFFER_ERROR;
  }

  return app_threadx_uart_send_text((const char *)g_uart_command_tx_line);
}

/**
  * @brief  Encode one binary chunk into Base64 text.
  * @param  input_ptr Source byte buffer.
  * @param  input_size Number of source bytes.
  * @param  output_ptr Output text buffer.
  * @param  output_capacity Size of @p output_ptr in bytes.
  * @retval uint32_t Number of output bytes written without terminator.
  */
static uint32_t app_threadx_base64_encode(const uint8_t *input_ptr,
                                          uint32_t input_size,
                                          char *output_ptr,
                                          uint32_t output_capacity)
{
  static const char g_base64_table[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  uint32_t input_index = 0U;
  uint32_t output_index = 0U;

  if ((input_ptr == NULL) || (output_ptr == NULL))
  {
    return 0U;
  }

  while (input_index < input_size)
  {
    uint32_t remain = input_size - input_index;
    uint8_t b0 = input_ptr[input_index++];
    uint8_t b1 = (remain > 1U) ? input_ptr[input_index++] : 0U;
    uint8_t b2 = (remain > 2U) ? input_ptr[input_index++] : 0U;

    if ((output_index + 4U) >= output_capacity)
    {
      return 0U;
    }

    output_ptr[output_index++] = g_base64_table[(b0 >> 2) & 0x3FU];
    output_ptr[output_index++] = g_base64_table[((b0 & 0x03U) << 4) | ((b1 >> 4) & 0x0FU)];
    output_ptr[output_index++] = (remain > 1U) ? g_base64_table[((b1 & 0x0FU) << 2) | ((b2 >> 6) & 0x03U)] : '=';
    output_ptr[output_index++] = (remain > 2U) ? g_base64_table[b2 & 0x3FU] : '=';
  }

  output_ptr[output_index] = '\0';
  return output_index;
}

/**
  * @brief  Send the current snapshot file list over the serial file protocol.
  * @retval UINT FileX status code.
  */
static UINT app_threadx_uart_send_snapshot_list(void)
{
  UINT status;
  uint32_t entry_count = 0U;
  uint32_t entry_index;

  status = app_filex_snapshot_get_list((CHAR *)g_uart_file_snapshot_names,
                                       CFG_UART_FILE_MAX_LISTED_SNAPSHOTS,
                                       CFG_UART_FILE_NAME_STRIDE,
                                       &entry_count);
  if (status != FX_SUCCESS)
  {
    return status;
  }

  status = app_threadx_uart_send_text_fmt("LIST %lu\n", (unsigned long)entry_count);
  if (status != FX_SUCCESS)
  {
    return status;
  }

  for (entry_index = 0U; entry_index < entry_count; entry_index++)
  {
    status = app_threadx_uart_send_text_fmt("NAME %s\n", g_uart_file_snapshot_names[entry_index]);
    if (status != FX_SUCCESS)
    {
      return status;
    }
  }

  return app_threadx_uart_send_text("LIST_END\n");
}

/**
  * @brief  Send one named snapshot as raw RGB565 chunks over the serial file protocol.
  * @param  file_name_ptr Snapshot file name in THMxxxxx.BMP format.
  * @retval UINT FileX/HAL status code.
  */
static UINT app_threadx_uart_send_snapshot_named(const CHAR *file_name_ptr)
{
  UINT status;
  uint16_t width = 0U;
  uint16_t height = 0U;
  uint32_t total_bytes;
  const uint8_t *payload_ptr;
  uint32_t payload_offset = 0U;
  uint32_t sequence = 0U;

  if (file_name_ptr == NULL)
  {
    return FX_PTR_ERROR;
  }

  status = app_filex_snapshot_load_rgb565(file_name_ptr,
                                          g_uart_file_rgb565_frame,
                                          CFG_UART_FILE_MAX_PIXELS,
                                          &width,
                                          &height);
  if (status != FX_SUCCESS)
  {
    return status;
  }

  total_bytes = (uint32_t)width * (uint32_t)height * sizeof(uint16_t);
  payload_ptr = (const uint8_t *)(const void *)g_uart_file_rgb565_frame;

  status = app_threadx_uart_send_text_fmt("FILE_BEGIN %s %u %u %lu\n",
                                          file_name_ptr,
                                          (unsigned int)width,
                                          (unsigned int)height,
                                          (unsigned long)total_bytes);
  if (status != FX_SUCCESS)
  {
    return status;
  }

  while (payload_offset < total_bytes)
  {
    uint32_t chunk_bytes = total_bytes - payload_offset;
    uint32_t encoded_bytes;

    if (chunk_bytes > CFG_UART_FILE_BASE64_CHUNK_BYTES)
    {
      chunk_bytes = CFG_UART_FILE_BASE64_CHUNK_BYTES;
    }

    encoded_bytes = app_threadx_base64_encode(&payload_ptr[payload_offset],
                                              chunk_bytes,
                                              (char *)g_uart_file_chunk_base64,
                                              sizeof(g_uart_file_chunk_base64));
    if (encoded_bytes == 0U)
    {
      return FX_BUFFER_ERROR;
    }

    status = app_threadx_uart_send_text_fmt("DATA %lu %s\n",
                                            (unsigned long)sequence,
                                            g_uart_file_chunk_base64);
    if (status != FX_SUCCESS)
    {
      return status;
    }

    payload_offset += chunk_bytes;
    sequence++;
  }

  return app_threadx_uart_send_text("FILE_END\n");
}

/**
  * @brief  Send the latest available snapshot over the serial file protocol.
  * @retval UINT FileX/HAL status code.
  */
static UINT app_threadx_uart_send_snapshot_latest(void)
{
  UINT status;
  uint32_t entry_count = 0U;

  status = app_filex_snapshot_get_list((CHAR *)g_uart_file_snapshot_names,
                                       CFG_UART_FILE_MAX_LISTED_SNAPSHOTS,
                                       CFG_UART_FILE_NAME_STRIDE,
                                       &entry_count);
  if (status != FX_SUCCESS)
  {
    return status;
  }
  if (entry_count == 0U)
  {
    return FX_NO_MORE_ENTRIES;
  }

  return app_threadx_uart_send_snapshot_named(g_uart_file_snapshot_names[entry_count - 1U]);
}

/**
  * @brief  Process one ASCII file-protocol command line.
  * @param  command_line_ptr Null-terminated command text.
  * @retval None
  */
static void app_threadx_uart_process_command_line(const uint8_t *command_line_ptr)
{
  UINT status = FX_SUCCESS;
  const char *command_ptr = (const char *)command_line_ptr;
  const char *actual_mode_text = NULL;

  if ((command_line_ptr == NULL) || (command_line_ptr[0] == '\0'))
  {
    return;
  }

  if (strcmp(command_ptr, "FILE_ENTER") == 0)
  {
    app_threadx_uart_file_hold_set(APP_UART_FILE_HOLD_WEB);
    status = app_filex_prepare();
    if (status == FX_SUCCESS)
    {
      actual_mode_text = (app_threadx_uart_file_mode_active_internal() != 0U) ? "FILE_MODE" : "STREAM_MODE";
      (void)app_threadx_uart_send_text_fmt("OK %s\n", actual_mode_text);
    }
    else
    {
      app_threadx_uart_file_hold_clear(APP_UART_FILE_HOLD_WEB);
      (void)app_threadx_uart_send_text_fmt("ERR %s\n", app_filex_status_to_string(status));
    }
    return;
  }

  if (strcmp(command_ptr, "FILE_EXIT") == 0)
  {
    app_threadx_uart_file_hold_clear(APP_UART_FILE_HOLD_WEB);
    actual_mode_text = (app_threadx_uart_file_mode_active_internal() != 0U) ? "FILE_MODE" : "STREAM_MODE";
    (void)app_threadx_uart_send_text_fmt("OK %s\n", actual_mode_text);
    return;
  }

  if ((strcmp(command_ptr, "FILE_LIST") == 0) || (strcmp(command_ptr, "FILE_GET_LATEST") == 0) ||
      (strncmp(command_ptr, "FILE_GET ", 9) == 0))
  {
    app_threadx_uart_file_hold_set(APP_UART_FILE_HOLD_WEB);
    g_uart_web_file_hold_expire_tick = tx_time_get() + ((CFG_UART_FILE_WEB_TIMEOUT_TICKS > 0U) ? CFG_UART_FILE_WEB_TIMEOUT_TICKS : 1U);
  }

  if (strcmp(command_ptr, "FILE_LIST") == 0)
  {
    status = app_threadx_uart_send_snapshot_list();
  }
  else if (strcmp(command_ptr, "FILE_GET_LATEST") == 0)
  {
    status = app_threadx_uart_send_snapshot_latest();
  }
  else if (strncmp(command_ptr, "FILE_GET ", 9) == 0)
  {
    status = app_threadx_uart_send_snapshot_named((const CHAR *)(command_ptr + 9));
  }
  else
  {
    status = FX_INVALID_PATH;
  }

  if (status != FX_SUCCESS)
  {
    (void)app_threadx_uart_send_text_fmt("ERR %s\n", app_filex_status_to_string(status));
  }
}

/**
  * @brief  Pop one byte captured by the USART1 receive interrupt.
  * @param  rx_byte_ptr Destination byte pointer.
  * @retval uint8_t 1 when a byte was returned, otherwise 0.
  */
static uint8_t app_threadx_uart_command_rx_pop(uint8_t *rx_byte_ptr)
{
  uint16_t tail;

  if (rx_byte_ptr == NULL)
  {
    return 0U;
  }

  tail = g_uart_command_rx_tail;
  if (tail == g_uart_command_rx_head)
  {
    return 0U;
  }

  __DMB();
  *rx_byte_ptr = g_uart_command_rx_ring[tail];
  g_uart_command_rx_tail = (uint16_t)((tail + 1U) & CFG_UART_COMMAND_RX_RING_MASK);
  return 1U;
}

/**
  * @brief  UART command thread entry for gallery/file transfer commands.
  * @param  thread_input Unused thread input parameter.
  * @retval None
  */
static VOID app_threadx_uart_command_thread_entry(ULONG thread_input)
{
  uint32_t command_length = 0U;

  TX_PARAMETER_NOT_USED(thread_input);
  g_uart_command_rx_head = 0U;
  g_uart_command_rx_tail = 0U;
  (void)HAL_UART_Receive_IT(&huart1, &g_uart_command_rx_irq_byte, 1U);

  for (;;)
  {
    uint8_t rx_byte = 0U;
    ULONG tick_now;

    if ((g_uart_file_hold_mask & APP_UART_FILE_HOLD_WEB) != 0U)
    {
      tick_now = tx_time_get();
      if (((int32_t)(tick_now - g_uart_web_file_hold_expire_tick) >= 0) && (g_uart_web_file_hold_expire_tick != 0U))
      {
        app_threadx_uart_file_hold_clear(APP_UART_FILE_HOLD_WEB);
      }
    }

    if (app_threadx_uart_command_rx_pop(&rx_byte) == 0U)
    {
      if (huart1.RxState == HAL_UART_STATE_READY)
      {
        (void)HAL_UART_Receive_IT(&huart1, &g_uart_command_rx_irq_byte, 1U);
      }
      tx_thread_sleep(1U);
      continue;
    }

    if (rx_byte == '\r')
    {
      continue;
    }

    if (rx_byte == '\n')
    {
      g_uart_command_rx_line[command_length] = '\0';
      if (command_length > 0U)
      {
        app_threadx_uart_process_command_line(g_uart_command_rx_line);
      }
      command_length = 0U;
      continue;
    }

    if (command_length < (sizeof(g_uart_command_rx_line) - 1U))
    {
      g_uart_command_rx_line[command_length++] = rx_byte;
    }
    else
    {
      command_length = 0U;
      (void)app_threadx_uart_send_text("ERR Buffer\n");
    }
  }
}

/**
  * @brief  UART streaming thread entry.
  * @param  thread_input Unused thread input parameter.
  * @retval None
  */
static VOID app_threadx_uart_stream_thread_entry(ULONG thread_input)
{
  uint32_t frame_counter_last = 0U;

  TX_PARAMETER_NOT_USED(thread_input);

  for (;;)
  {
    uint32_t frame_counter_now;
    const uint16_t *temp14_frame;
    uint32_t tx_bytes;

    if (g_tiny1c_app_started == 0U)
    {
      tx_thread_sleep(10U);
      continue;
    }

    if (app_threadx_uart_file_mode_active_internal() != 0U)
    {
      tx_thread_sleep(10U);
      continue;
    }

    if (g_yolov8n_inference_active != 0U)
    {
      tx_thread_sleep(1U);
      continue;
    }

    if (g_uart_stream_tx_busy != 0U)
    {
      tx_thread_sleep(1U);
      continue;
    }

    frame_counter_now = tiny1c_thermal_app_get_frame_counter();
    if ((frame_counter_now == 0U) || (frame_counter_now == frame_counter_last))
    {
      tx_thread_sleep(CFG_UART_STREAM_PERIOD_TICKS);
      continue;
    }

    temp14_frame = tiny1c_thermal_app_get_temp14_frame();
    if (temp14_frame == NULL)
    {
      tx_thread_sleep(CFG_UART_STREAM_PERIOD_TICKS);
      continue;
    }

    tx_bytes = app_threadx_uart_stream_build_packet(g_uart_stream_tx_buffer, temp14_frame, frame_counter_now);
    if (tx_bytes == 0U)
    {
      tx_thread_sleep(CFG_UART_STREAM_PERIOD_TICKS);
      continue;
    }

    app_threadx_uart_stream_clean_dcache(g_uart_stream_tx_buffer, tx_bytes);
    if (tx_mutex_get(&g_uart_ai_schedule_mutex, TX_WAIT_FOREVER) == TX_SUCCESS)
    {
      if ((g_yolov8n_inference_active == 0U) &&
          (g_uart_stream_tx_busy == 0U) &&
          (app_threadx_uart_file_mode_active_internal() == 0U))
      {
        if (HAL_UART_Transmit_DMA(&huart1, g_uart_stream_tx_buffer, tx_bytes) == HAL_OK)
        {
          g_uart_stream_start_count++;
          g_uart_stream_tx_busy = 1U;
          frame_counter_last = frame_counter_now;
        }
        else
        {
          g_uart_stream_error_count++;
        }
      }
      tx_mutex_put(&g_uart_ai_schedule_mutex);
    }

    tx_thread_sleep((g_yolov8n_inference_active != 0U) ?
                    1U : CFG_UART_STREAM_PERIOD_TICKS);
  }
}

/**
  * @brief  Build one downsampled temperature packet for UART transmission.
  * @param  tx_buffer Pointer to the transmission buffer.
  * @param  temp14_frame Pointer to the latest 14-bit temperature frame.
  * @param  frame_counter Processed frame sequence number.
  * @retval uint32_t Total packet length in bytes.
  */
static uint32_t app_threadx_uart_stream_build_packet(uint8_t *tx_buffer, const uint16_t *temp14_frame, uint32_t frame_counter)
{
  app_threadx_uart_stream_header_t *header_ptr;
  uint16_t *payload_ptr;
  uint32_t y_out;
  uint32_t x_out;
  uint16_t min_temp14 = 0xFFFFU;
  uint16_t max_temp14 = 0U;
  uint16_t center_temp14;

  if ((tx_buffer == NULL) || (temp14_frame == NULL))
  {
    return 0U;
  }

  header_ptr = (app_threadx_uart_stream_header_t *)tx_buffer;
  payload_ptr = (uint16_t *)(void *)(tx_buffer + sizeof(app_threadx_uart_stream_header_t));
  center_temp14 = 0U;

  for (y_out = 0U; y_out < CFG_UART_STREAM_FRAME_HEIGHT; y_out++)
  {
    uint32_t y_base = y_out * CFG_UART_STREAM_DOWNSAMPLE_STEP_Y;

    for (x_out = 0U; x_out < CFG_UART_STREAM_FRAME_WIDTH; x_out++)
    {
      uint32_t x_base = x_out * CFG_UART_STREAM_DOWNSAMPLE_STEP_X;
      uint32_t y_inner;
      uint32_t x_inner;
      uint32_t sum_temp14 = 0U;
      uint16_t temp14_value;

      for (y_inner = 0U; y_inner < CFG_UART_STREAM_DOWNSAMPLE_STEP_Y; y_inner++)
      {
        for (x_inner = 0U; x_inner < CFG_UART_STREAM_DOWNSAMPLE_STEP_X; x_inner++)
        {
          sum_temp14 += app_threadx_temp14_get_preview_oriented_sample(
              temp14_frame,
              CFG_UART_STREAM_SOURCE_WIDTH,
              CFG_UART_STREAM_SOURCE_HEIGHT,
              (uint16_t)(x_base + x_inner),
              (uint16_t)(y_base + y_inner));
        }
      }

      temp14_value = (uint16_t)(sum_temp14 / (CFG_UART_STREAM_DOWNSAMPLE_STEP_X * CFG_UART_STREAM_DOWNSAMPLE_STEP_Y));
      payload_ptr[(y_out * CFG_UART_STREAM_FRAME_WIDTH) + x_out] = temp14_value;

      if (temp14_value < min_temp14)
      {
        min_temp14 = temp14_value;
      }

      if (temp14_value > max_temp14)
      {
        max_temp14 = temp14_value;
      }
    }
  }

  center_temp14 = payload_ptr[((CFG_UART_STREAM_FRAME_HEIGHT / 2U) * CFG_UART_STREAM_FRAME_WIDTH) +
                              (CFG_UART_STREAM_FRAME_WIDTH / 2U)];

  header_ptr->sync_word = CFG_UART_STREAM_SYNC_WORD;
  header_ptr->packet_type = CFG_UART_STREAM_PACKET_TYPE_TEMP14;
  header_ptr->frame_counter = frame_counter;
  header_ptr->frame_width = CFG_UART_STREAM_FRAME_WIDTH;
  header_ptr->frame_height = CFG_UART_STREAM_FRAME_HEIGHT;
  header_ptr->payload_bytes = (uint16_t)CFG_UART_STREAM_PAYLOAD_BYTES;
  header_ptr->center_temp14 = center_temp14;
  header_ptr->min_temp14 = min_temp14;
  header_ptr->max_temp14 = max_temp14;

  return (uint32_t)(sizeof(app_threadx_uart_stream_header_t) + CFG_UART_STREAM_PAYLOAD_BYTES);
}

/**
  * @brief  Clean D-Cache for a DMA transmission buffer.
  * @param  buffer_addr Buffer start address.
  * @param  buffer_size Buffer length in bytes.
  * @retval None
  */
static void app_threadx_uart_stream_clean_dcache(void *buffer_addr, uint32_t buffer_size)
{
  app_threadx_dcache_clean_by_addr(buffer_addr, buffer_size);
}

/**
  * @brief  UART DMA transmission complete callback.
  * @param  uart_handle Pointer to the UART handle.
  * @retval None
  */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *uart_handle)
{
  if ((uart_handle != NULL) && (uart_handle->Instance == USART1))
  {
    g_uart_stream_complete_count++;
    g_uart_stream_tx_busy = 0U;
  }
}

/**
  * @brief  USART1 receive-complete callback for the file-command ring buffer.
  * @param  uart_handle Pointer to the UART handle.
  * @retval None
  */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart_handle)
{
  if ((uart_handle != NULL) && (uart_handle->Instance == USART1))
  {
    uint16_t head = g_uart_command_rx_head;
    uint16_t next_head = (uint16_t)((head + 1U) & CFG_UART_COMMAND_RX_RING_MASK);

    if (next_head != g_uart_command_rx_tail)
    {
      g_uart_command_rx_ring[head] = g_uart_command_rx_irq_byte;
      __DMB();
      g_uart_command_rx_head = next_head;
    }
    (void)HAL_UART_Receive_IT(&huart1, &g_uart_command_rx_irq_byte, 1U);
  }
}

/**
  * @brief  UART error callback.
  * @param  uart_handle Pointer to the UART handle.
  * @retval None
  */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart_handle)
{
  if ((uart_handle != NULL) && (uart_handle->Instance == USART1))
  {
    g_uart_stream_error_count++;
    g_uart_stream_tx_busy = 0U;
    if (huart1.RxState == HAL_UART_STATE_READY)
    {
      (void)HAL_UART_Receive_IT(&huart1, &g_uart_command_rx_irq_byte, 1U);
    }
  }
}

/* USER CODE END 1 */
