#ifndef APP_CAMERA_RESOLUTION_H
#define APP_CAMERA_RESOLUTION_H

/*
 * Keep the same central 1280x960 sensor field used by the former 640x480
 * binned mode.  Capture it without sensor binning, then let DCMIPP Pipe1
 * downsize to 800x600 RGB565 for the GUI, fusion and YOLO paths.
 */
#define APP_IMX219_SENSOR_WIDTH                1280U
#define APP_IMX219_SENSOR_HEIGHT               960U
#define APP_IMX219_FRAME_WIDTH                 800U
#define APP_IMX219_FRAME_HEIGHT                600U

#define APP_IMX219_DOWNSIZE_H_RATIO            \
  ((8192U * APP_IMX219_SENSOR_WIDTH) / APP_IMX219_FRAME_WIDTH)
#define APP_IMX219_DOWNSIZE_V_RATIO            \
  ((8192U * APP_IMX219_SENSOR_HEIGHT) / APP_IMX219_FRAME_HEIGHT)
#define APP_IMX219_DOWNSIZE_H_DIV_FACTOR       \
  (((1024U * 8192U) - 1U) / APP_IMX219_DOWNSIZE_H_RATIO)
#define APP_IMX219_DOWNSIZE_V_DIV_FACTOR       \
  (((1024U * 8192U) - 1U) / APP_IMX219_DOWNSIZE_V_RATIO)

#if (((APP_IMX219_FRAME_WIDTH * 2U) & 0x0FU) != 0U)
#error "The DCMIPP RGB565 output pitch must be a multiple of 16 bytes."
#endif

#endif /* APP_CAMERA_RESOLUTION_H */
