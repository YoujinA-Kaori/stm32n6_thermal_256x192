#ifndef TINY1C_THERMAL_APP_H
#define TINY1C_THERMAL_APP_H

#include <stdint.h>
#include "dcmi.h"
#include "tiny1c_vdcmd_app.h"

#ifndef CFG_TINY1C_CAPTURE_ONLY_DIAGNOSTIC
#define CFG_TINY1C_CAPTURE_ONLY_DIAGNOSTIC 0U
#endif

#ifndef CFG_TINY1C_REPAIR_DIAGNOSTIC
#define CFG_TINY1C_REPAIR_DIAGNOSTIC 0U
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    uint16_t center_temp14;
    uint16_t min_temp14;
    uint16_t max_temp14;
    uint16_t min_temp_x;
    uint16_t min_temp_y;
    uint16_t max_temp_x;
    uint16_t max_temp_y;
} tiny1c_thermal_extrema_t;

/**
 * @brief Start the Tiny1-C temperature streaming application.
 * @param None
 * @return ir_error_t `IR_SUCCESS` indicates the startup completed successfully.
 */
ir_error_t tiny1c_thermal_app_start(void);

/**
 * @brief Poll and process the latest Tiny1-C temperature frame.
 * @param None
 * @return None
 */
void tiny1c_thermal_app_process(void);

/**
 * @brief Handle the DCMI frame-complete callback for the temperature stream.
 * @param dcmi_handle Pointer to the DCMI handle.
 * @return None
 */
void tiny1c_thermal_app_on_frame_event(DCMI_HandleTypeDef *dcmi_handle);

/**
 * @brief Count DCMI VSYNC events for first-frame capture diagnostics.
 * @param dcmi_handle Pointer to the DCMI handle.
 * @return None
 */
void tiny1c_thermal_app_on_vsync_event(DCMI_HandleTypeDef *dcmi_handle);

/**
 * @brief Handle a DCMI synchronization or overflow error.
 * @param dcmi_handle Pointer to the DCMI handle.
 * @return None
 */
void tiny1c_thermal_app_on_error(DCMI_HandleTypeDef *dcmi_handle);

/**
 * @brief Get the capture-only diagnostic stage.
 * @param None
 * @return uint32_t Capture stage; 8 and above identify a capture error.
 */
uint32_t tiny1c_thermal_app_get_capture_diag_stage(void);

/**
 * @brief Get the accumulated DCMI/GPDMA capture error count.
 * @param None
 * @return uint32_t Number of capture errors observed since startup.
 */
uint32_t tiny1c_thermal_app_get_capture_error_count(void);

/**
 * @brief Get the accumulated DCMI VSYNC event count.
 * @param None
 * @return uint32_t Number of VSYNC events observed since startup.
 */
uint32_t tiny1c_thermal_app_get_vsync_count(void);

/**
 * @brief Get the HAL DCMI linked-list segment countdown.
 * @param None
 * @return uint32_t Remaining HAL segment-update count.
 */
uint32_t tiny1c_thermal_app_get_dma_segment_count(void);

/**
 * @brief Get the current GPDMA block byte countdown.
 * @param None
 * @return uint32_t Remaining bytes in the active linked-list block.
 */
uint32_t tiny1c_thermal_app_get_dma_block_remaining(void);

/**
 * @brief Get packed raw-frame quarter and Y14 byte-order diagnostics.
 * @param None
 * @return uint32_t Q0..Q3 range levels in nibbles 0..3, normal/swapped Y14 scores in nibbles 4..5.
 */
uint32_t tiny1c_thermal_app_get_raw_frame_diag(void);

/**
 * @brief Get the latest decoded Y14 temperature frame buffer.
 * @param None
 * @return const uint16_t* Pointer to the Y14 frame buffer.
 */
const uint16_t *tiny1c_thermal_app_get_temp14_frame(void);

/**
 * @brief Get an atomic snapshot of the latest calibrated frame extrema.
 * @param extrema Pointer receiving temperatures and zero-based sensor coordinates.
 * @return uint8_t Non-zero when a complete snapshot is available.
 */
uint8_t tiny1c_thermal_app_get_frame_extrema(tiny1c_thermal_extrema_t *extrema);

/**
 * @brief Convert one inverse raw module value to calibrated Kelvin x 16.
 * @param raw_temp14 Uncorrected module value after Y14 unpacking.
 * @return uint16_t Calibrated Kelvin x 16 value for the active gain.
 */
uint16_t tiny1c_thermal_app_calibrate_temp14(uint16_t raw_temp14);

/**
 * @brief Select the calibration curve matching the module gain mode.
 * @param gain_high Non-zero for high gain, zero for low gain.
 * @return None
 */
void tiny1c_thermal_app_set_gain_high(uint8_t gain_high);

/**
 * @brief Get the temperature frame width.
 * @param None
 * @return uint16_t Frame width in pixels.
 */
uint16_t tiny1c_thermal_app_get_frame_width(void);

/**
 * @brief Get the temperature frame height.
 * @param None
 * @return uint16_t Frame height in pixels.
 */
uint16_t tiny1c_thermal_app_get_frame_height(void);

/**
 * @brief Get the number of frames that have been decoded and rendered.
 * @param None
 * @return uint32_t Processed frame counter.
 */
uint32_t tiny1c_thermal_app_get_frame_counter(void);

/**
 * @brief Override the center temperature overlay value in 0.01 degrees Celsius.
 * @param center_temp_centi_c Compensated center temperature in centi-degrees Celsius.
 * @return None
 */
void tiny1c_thermal_app_set_center_temp_centi_c(int32_t center_temp_centi_c);

/**
 * @brief Get the RGB565 preview buffer rendered from the latest thermal frame.
 * @param None
 * @return const uint16_t* Pointer to the RGB565 preview buffer.
 */
const uint16_t *tiny1c_thermal_app_get_rgb565_frame(void);

/**
 * @brief Get the preview buffer width in pixels.
 * @param None
 * @return uint16_t Preview width.
 */
uint16_t tiny1c_thermal_app_get_preview_width(void);

/**
 * @brief Get the preview buffer height in pixels.
 * @param None
 * @return uint16_t Preview height.
 */
uint16_t tiny1c_thermal_app_get_preview_height(void);

/**
 * @brief Get the current center temperature overlay value in 0.01 degrees Celsius.
 * @param None
 * @return int32_t Center temperature in centi-degrees Celsius.
 */
int32_t tiny1c_thermal_app_get_center_temp_centi_c(void);

/**
 * @brief Trigger one manual Tiny1-C FFC/B-update cycle.
 * @param None
 * @return ir_error_t `IR_SUCCESS` indicates the request was accepted.
 */
ir_error_t tiny1c_thermal_app_force_ffc(void);

/**
 * @brief Set preview mirror/flip flags for the rendered RGB565 frame.
 * @param mirror_enable Non-zero to mirror horizontally.
 * @param flip_enable Non-zero to flip vertically.
 * @return None
 */
void tiny1c_thermal_app_set_preview_transform(uint8_t mirror_enable, uint8_t flip_enable);

/**
 * @brief Set preview contrast level from the GUI slider.
 * @param contrast_slider_value Slider value in range 0..100.
 * @return None
 */
void tiny1c_thermal_app_set_preview_contrast(uint8_t contrast_slider_value);

/**
 * @brief Get whether preview horizontal mirror is enabled.
 * @param None
 * @return uint8_t Non-zero when horizontal mirror is enabled.
 */
uint8_t tiny1c_thermal_app_get_preview_mirror_enabled(void);

/**
 * @brief Get whether preview vertical flip is enabled.
 * @param None
 * @return uint8_t Non-zero when vertical flip is enabled.
 */
uint8_t tiny1c_thermal_app_get_preview_flip_enabled(void);

/**
 * @brief Map one raw temp14 frame coordinate into the current preview-oriented frame coordinate.
 * @param source_x Source-frame X coordinate in range 0..255.
 * @param source_y Source-frame Y coordinate in range 0..191.
 * @param dest_x Pointer to the transformed X coordinate, may be NULL.
 * @param dest_y Pointer to the transformed Y coordinate, may be NULL.
 * @return None
 */
void tiny1c_thermal_app_transform_frame_point(uint16_t source_x,
                                              uint16_t source_y,
                                              uint16_t *dest_x,
                                              uint16_t *dest_y);

#ifdef __cplusplus
}
#endif

#endif /* TINY1C_THERMAL_APP_H */
