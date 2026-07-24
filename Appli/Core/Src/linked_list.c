/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : linked_list.c
  * Description        : This file provides code for the configuration
  *                      of the LinkedList.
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
#include "linked_list.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

#define CAMERA_DMA_NODE_COUNT 4U
#define CAMERA_DMA_NODE_BYTES 49152U

/*
 * The linker places these objects in .noncacheable, but this application does
 * not currently create an MPU region for that section.  Keep every descriptor
 * on its own cache-line boundary; the DCMI HAL explicitly cleans the nodes
 * before GPDMA fetches them.
 */
DMA_NodeTypeDef Node_Buffer1 __NON_CACHEABLE __attribute__((aligned(32)));
DMA_QListTypeDef CameraQueue;
DMA_NodeTypeDef Node_Buffer2 __NON_CACHEABLE __attribute__((aligned(32)));
DMA_NodeTypeDef Node_Buffer3 __NON_CACHEABLE __attribute__((aligned(32)));
DMA_NodeTypeDef Node_Buffer4 __NON_CACHEABLE __attribute__((aligned(32)));

static DMA_NodeTypeDef *const s_camera_nodes[CAMERA_DMA_NODE_COUNT] =
{
  &Node_Buffer1,
  &Node_Buffer2,
  &Node_Buffer3,
  &Node_Buffer4
};

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/**
  * @brief  DMA Linked-list CameraQueue configuration
  * @param  None
  * @retval None
  */
HAL_StatusTypeDef MX_CameraQueue_Config(void)
{
  HAL_StatusTypeDef ret = HAL_OK;
  /* DMA node configuration declaration */
  DMA_NodeConfTypeDef pNodeConfig = {0};

  /* Set node configuration ################################################*/
  pNodeConfig.NodeType = DMA_GPDMA_LINEAR_NODE;
  pNodeConfig.Init.Request = GPDMA1_REQUEST_DCMI_PSSI;
  pNodeConfig.Init.BlkHWRequest = DMA_BREQ_SINGLE_BURST;
  pNodeConfig.Init.Direction = DMA_PERIPH_TO_MEMORY;
  pNodeConfig.Init.SrcInc = DMA_SINC_FIXED;
  pNodeConfig.Init.DestInc = DMA_DINC_INCREMENTED;
  pNodeConfig.Init.SrcDataWidth = DMA_SRC_DATAWIDTH_WORD;
  pNodeConfig.Init.DestDataWidth = DMA_DEST_DATAWIDTH_WORD;
  pNodeConfig.Init.SrcBurstLength = 1U;
  pNodeConfig.Init.DestBurstLength = 1U;
  /*
   * STM32N6 GPDMA peripheral-to-memory nodes use port 0 for the peripheral
   * source and port 1 for the memory destination.  Match that routing here to
   * avoid source/destination contention on port 0.
   */
  pNodeConfig.Init.TransferAllocatedPort = DMA_SRC_ALLOCATED_PORT0|DMA_DEST_ALLOCATED_PORT1;
  /*
   * One queue execution represents one complete DCMI snapshot.  Generate a
   * transfer-complete event only after node 4; per-node events are required by
   * the HAL two-node ping-pong scheme, not by these four fixed destinations.
   */
  pNodeConfig.Init.TransferEventMode = DMA_TCEM_LAST_LL_ITEM_TRANSFER;
  pNodeConfig.Init.Mode = DMA_NORMAL;
  pNodeConfig.TriggerConfig.TriggerPolarity = DMA_TRIG_POLARITY_MASKED;
  pNodeConfig.DataHandlingConfig.DataExchange = DMA_EXCHANGE_NONE;
  pNodeConfig.DataHandlingConfig.DataAlignment = DMA_DATA_RIGHTALIGN_ZEROPADDED;
  /*
   * HAL_DCMI_Start_DMA() replaces source, destination and block size before
   * starting the queue.  Keep a valid aligned placeholder so node validation
   * does not depend on assert configuration.
   */
  pNodeConfig.SrcAddress = (uint32_t)&DCMI->DR;
  pNodeConfig.DstAddress = (uint32_t)&Node_Buffer1;
  pNodeConfig.DataSize = CAMERA_DMA_NODE_BYTES;
  pNodeConfig.SrcSecure = DMA_CHANNEL_SRC_SEC;
  pNodeConfig.DestSecure = DMA_CHANNEL_DEST_SEC;

  /* Build Node_Buffer1 Node */
  ret |= HAL_DMAEx_List_BuildNode(&pNodeConfig, &Node_Buffer1);

  /* Insert Node_Buffer1 to Queue */
  ret |= HAL_DMAEx_List_InsertNode_Tail(&CameraQueue, &Node_Buffer1);

  /* Set node configuration ################################################*/

  /* Build Node_Buffer2 Node */
  ret |= HAL_DMAEx_List_BuildNode(&pNodeConfig, &Node_Buffer2);

  /* Insert Node_Buffer2 to Queue */
  ret |= HAL_DMAEx_List_InsertNode_Tail(&CameraQueue, &Node_Buffer2);

  /* Set node configuration ################################################*/

  /* Build Node_Buffer3 Node */
  ret |= HAL_DMAEx_List_BuildNode(&pNodeConfig, &Node_Buffer3);

  /* Insert Node_Buffer3 to Queue */
  ret |= HAL_DMAEx_List_InsertNode_Tail(&CameraQueue, &Node_Buffer3);

  /* Set node configuration ################################################*/

  /* Build Node_Buffer4 Node */
  ret |= HAL_DMAEx_List_BuildNode(&pNodeConfig, &Node_Buffer4);

  /* Insert Node_Buffer4 to Queue */
  ret |= HAL_DMAEx_List_InsertNode_Tail(&CameraQueue, &Node_Buffer4);

   return ret;
}

/**
  * @brief  Set four fixed destinations for one 256x384x2-byte camera frame.
  * @param  frame_buffer First byte of the combined YUV422 + Y14 frame.
  * @param  node_bytes Number of bytes transferred by each GPDMA node.
  * @retval HAL status
  */
HAL_StatusTypeDef MX_CameraQueue_SetFrameBuffer(uint32_t frame_buffer, uint32_t node_bytes)
{
  uint32_t node_index;

  if ((frame_buffer == 0U) ||
      (node_bytes == 0U) ||
      (node_bytes > DMA_CBR1_BNDT))
  {
    return HAL_ERROR;
  }

  for (node_index = 0U; node_index < CAMERA_DMA_NODE_COUNT; node_index++)
  {
    DMA_NodeTypeDef *node = s_camera_nodes[node_index];

    node->LinkRegisters[NODE_CBR1_DEFAULT_OFFSET] = node_bytes;
    node->LinkRegisters[NODE_CSAR_DEFAULT_OFFSET] = (uint32_t)&DCMI->DR;
    node->LinkRegisters[NODE_CDAR_DEFAULT_OFFSET] =
        frame_buffer + (node_index * node_bytes);
    SCB_CleanDCache_by_Addr((uint32_t *)node, (int32_t)sizeof(DMA_NodeTypeDef));
  }

  return HAL_OK;
}
