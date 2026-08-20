/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : fatfs_platform.c
  * @brief          : fatfs_platform source file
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
#include "fatfs_platform.h"

uint8_t	BSP_PlatformIsDetected(void) {
    uint8_t status = SD_PRESENT;
    /* TEMPORARY: card-detect (PD3) behavior has been inconsistent/unclear
     * on hardware (see sd_det_pin_raw - reads LOW at boot even with a card
     * seated, well past any plausible debounce settling time). Bypassing
     * the detect gate entirely so we can test actual SD card communication
     * without being blocked by this pin. Restore the real check once the
     * detect line itself is sorted out on hardware. Gets reverted by CubeMX
     * regen (this function is outside the USER CODE markers) - reapply
     * here if SD mount starts failing with FR_DISK_ERR again after a regen. */
    (void)HAL_GPIO_ReadPin(SD_DETECT_GPIO_PORT, SD_DETECT_PIN);
    /* USER CODE BEGIN 1 */
    /* user code can be inserted here */
    /* USER CODE END 1 */
    return status;
}
