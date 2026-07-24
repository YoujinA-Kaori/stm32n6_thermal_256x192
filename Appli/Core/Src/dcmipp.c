/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    dcmipp.c
  * @brief   This file provides code for the configuration
  *          of the DCMIPP instances.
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
#include "dcmipp.h"
#include "app_camera_resolution.h"

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

DCMIPP_HandleTypeDef hdcmipp;

/* DCMIPP init function */
void MX_DCMIPP_Init(void)
{

  /* USER CODE BEGIN DCMIPP_Init 0 */

  /* USER CODE END DCMIPP_Init 0 */

  DCMIPP_CSI_PIPE_ConfTypeDef pCSI_PipeConfig = {0};
  DCMIPP_CSI_ConfTypeDef pCSI_Config = {0};
  DCMIPP_CSI_VCFilteringConfTypeDef pCSI_VCFilteringConfig = {0};
  DCMIPP_PipeConfTypeDef pPipeConfig = {0};
  DCMIPP_DownsizeTypeDef pDownsizeConfig = {0};
  DCMIPP_RawBayer2RGBConfTypeDef pRawBayerConfig = {0};

  /* USER CODE BEGIN DCMIPP_Init 1 */

  /* USER CODE END DCMIPP_Init 1 */
  hdcmipp.Instance = DCMIPP;
  if (HAL_DCMIPP_Init(&hdcmipp) != HAL_OK)
  {
    Error_Handler();
  }

  /*
   * Keep the receiver bring-up order aligned with the board-verified IMX219
   * project: configure the D-PHY first, then VC filtering/format, and bind
   * Pipe1 last. This avoids enabling the packet path against stale CSI state.
   */
  /* IMX219: two physical data lanes at about 456 Mbit/s per lane. */
  pCSI_Config.PHYBitrate = DCMIPP_CSI_PHY_BT_450;
  pCSI_Config.DataLaneMapping = DCMIPP_CSI_PHYSICAL_DATA_LANES;
  pCSI_Config.NumberOfLanes = DCMIPP_CSI_TWO_DATA_LANES;
  if (HAL_DCMIPP_CSI_SetConfig(&hdcmipp, &pCSI_Config) != HAL_OK)
  {
    Error_Handler();
  }

  pCSI_VCFilteringConfig.DataTypeNB = 1U;
  pCSI_VCFilteringConfig.DataTypeClass[0] = DCMIPP_DT_RAW10;
  pCSI_VCFilteringConfig.DataTypeFormat[0] = DCMIPP_CSI_DT_BPP10;
  if (HAL_DCMIPP_CSI_SetVCFilteringConfig(&hdcmipp,
                                          DCMIPP_VIRTUAL_CHANNEL0,
                                          &pCSI_VCFilteringConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_DCMIPP_CSI_SetVCConfig(&hdcmipp, DCMIPP_VIRTUAL_CHANNEL0, DCMIPP_CSI_DT_BPP10) != HAL_OK)
  {
    Error_Handler();
  }

  /** Pipe 1 Config
  */
  pCSI_PipeConfig.DataTypeMode = DCMIPP_DTMODE_DTIDA;
  pCSI_PipeConfig.DataTypeIDA = DCMIPP_DT_RAW10;
  pCSI_PipeConfig.DataTypeIDB = DCMIPP_DT_RAW10;
  if (HAL_DCMIPP_CSI_PIPE_SetConfig(&hdcmipp, DCMIPP_PIPE1, &pCSI_PipeConfig) != HAL_OK)
  {
    Error_Handler();
  }

  pPipeConfig.FrameRate = DCMIPP_FRAME_RATE_ALL;
  pPipeConfig.PixelPipePitch = APP_IMX219_FRAME_WIDTH * 2U;
  pPipeConfig.PixelPackerFormat = DCMIPP_PIXEL_PACKER_FORMAT_RGB565_1;
  if (HAL_DCMIPP_PIPE_SetConfig(&hdcmipp, DCMIPP_PIPE1, &pPipeConfig) != HAL_OK)
  {
    Error_Handler();
  }

  pDownsizeConfig.VSize = APP_IMX219_FRAME_HEIGHT;
  pDownsizeConfig.HSize = APP_IMX219_FRAME_WIDTH;
  pDownsizeConfig.VRatio = APP_IMX219_DOWNSIZE_V_RATIO;
  pDownsizeConfig.HRatio = APP_IMX219_DOWNSIZE_H_RATIO;
  pDownsizeConfig.VDivFactor = APP_IMX219_DOWNSIZE_V_DIV_FACTOR;
  pDownsizeConfig.HDivFactor = APP_IMX219_DOWNSIZE_H_DIV_FACTOR;
  if (HAL_DCMIPP_PIPE_SetDownsizeConfig(&hdcmipp, DCMIPP_PIPE1, &pDownsizeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_DCMIPP_PIPE_EnableDownsize(&hdcmipp, DCMIPP_PIPE1) != HAL_OK)
  {
    Error_Handler();
  }

  pRawBayerConfig.VLineStrength = DCMIPP_RAWBAYER_ALGO_STRENGTH_8;
  pRawBayerConfig.HLineStrength = DCMIPP_RAWBAYER_ALGO_STRENGTH_8;
  pRawBayerConfig.RawBayerType = DCMIPP_RAWBAYER_RGGB;
  pRawBayerConfig.PeakStrength = DCMIPP_RAWBAYER_ALGO_STRENGTH_8;
  pRawBayerConfig.EdgeStrength = DCMIPP_RAWBAYER_ALGO_STRENGTH_8;
  if (HAL_DCMIPP_PIPE_SetISPRawBayer2RGBConfig(&hdcmipp, DCMIPP_PIPE1, &pRawBayerConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_DCMIPP_PIPE_EnableISPRawBayer2RGB(&hdcmipp, DCMIPP_PIPE1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN DCMIPP_Init 2 */

  /* USER CODE END DCMIPP_Init 2 */

}

void HAL_DCMIPP_MspInit(DCMIPP_HandleTypeDef* dcmippHandle)
{

  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};
  if(dcmippHandle->Instance==DCMIPP)
  {
  /* USER CODE BEGIN DCMIPP_MspInit 0 */

  /* USER CODE END DCMIPP_MspInit 0 */

  /** Initializes the peripherals clock
  */
    PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_DCMIPP|RCC_PERIPHCLK_CSI;
    PeriphClkInitStruct.DcmippClockSelection = RCC_DCMIPPCLKSOURCE_IC17;
    /*
     * Release inherits PLL1 = 800 MHz and PLL2 = 1000 MHz from the retained
     * 991_AI_People_Detection FSBL. Match its companion Application:
     * DCMIPP = PLL2 / 3 and CSI configuration clock = PLL1 / 40 = 20 MHz.
     */
    PeriphClkInitStruct.ICSelection[RCC_IC17].ClockSelection = RCC_ICCLKSOURCE_PLL2;
    PeriphClkInitStruct.ICSelection[RCC_IC17].ClockDivider = 3;
    PeriphClkInitStruct.ICSelection[RCC_IC18].ClockSelection = RCC_ICCLKSOURCE_PLL1;
    PeriphClkInitStruct.ICSelection[RCC_IC18].ClockDivider = 40;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
    {
      Error_Handler();
    }

    /* DCMIPP clock enable */
    __HAL_RCC_DCMIPP_CLK_ENABLE();
    __HAL_RCC_CSI_CLK_ENABLE();

    /*
     * Reset both halves of the visible-light receive path. Resetting CSI alone
     * can preserve DCMIPP packet/pipe state across an FSBL handoff or warm
     * reset, making identical Application images start intermittently.
     * DCMI/GPDMA used by Tiny1C are independent and are not touched here.
     */
    __HAL_RCC_DCMIPP_FORCE_RESET();
    __HAL_RCC_DCMIPP_RELEASE_RESET();
    __HAL_RCC_CSI_FORCE_RESET();
    __HAL_RCC_CSI_RELEASE_RESET();

    /* DCMIPP interrupt Init */
    HAL_NVIC_SetPriority(DCMIPP_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(DCMIPP_IRQn);
    HAL_NVIC_SetPriority(CSI_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(CSI_IRQn);
  /* USER CODE BEGIN DCMIPP_MspInit 1 */

    /*
     * HPDMA1 channel 15 belongs to the independent Tiny1C DCMI path.  Its
     * interrupt lifetime is owned by HAL_DCMI_MspInit(), not by CSI/DCMIPP.
     */

  /* USER CODE END DCMIPP_MspInit 1 */
  }
}

void HAL_DCMIPP_MspDeInit(DCMIPP_HandleTypeDef* dcmippHandle)
{

  if(dcmippHandle->Instance==DCMIPP)
  {
  /* USER CODE BEGIN DCMIPP_MspDeInit 0 */

  /* USER CODE END DCMIPP_MspDeInit 0 */
    /* Return both the DCMIPP core and CSI receiver to a deterministic state. */
    __HAL_RCC_DCMIPP_FORCE_RESET();
    __HAL_RCC_DCMIPP_RELEASE_RESET();
    __HAL_RCC_CSI_FORCE_RESET();
    __HAL_RCC_CSI_RELEASE_RESET();
    __HAL_RCC_DCMIPP_CLK_DISABLE();
    __HAL_RCC_CSI_CLK_DISABLE();

    /* DCMIPP interrupt Deinit */
    HAL_NVIC_DisableIRQ(DCMIPP_IRQn);
    HAL_NVIC_DisableIRQ(CSI_IRQn);
  /* USER CODE BEGIN DCMIPP_MspDeInit 1 */

    /* Do not disturb the Tiny1C HPDMA interrupt during a CSI recovery. */

  /* USER CODE END DCMIPP_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
