/**
 * @file    bsp_mpu.c
 * @brief   BSP MPU patch helpers (post CubeMX-generated MPU_Config()).
 *
 * Layer:
 *   USR / BSP
 *
 * See bsp_mpu.h for responsibilities and usage notes.
 *
 * Project:   DAC_SH_V1.2.8 Firmware (Pixel writer + USB control)
 *
 * Copyright:
 *   Carillon Technologies, 2026
 */

#include "bsp_mpu.h"

#include "stm32h7rsxx_hal.h"
#include "stm32h7rsxx.h"

/* FMC Bank1 base used as 16-bit parallel DAC window (A0..A2 -> address) */
#define BSP_FMC_DAC_BASE_ADDR   (0x60000000u)

void BSP_MPU_ConfigFmcDacWindow(void)
{
  MPU_Region_InitTypeDef s = {0};

  /* Configure FMC DAC window as Device-like memory:
     no cache, no buffer, execute-never. */
  s.Enable           = MPU_REGION_ENABLE;
  s.Number           = MPU_REGION_NUMBER5;         /* Keep higher priority than MX regions 0..4 */
  s.BaseAddress      = BSP_FMC_DAC_BASE_ADDR;
  s.Size             = MPU_REGION_SIZE_256B;       /* Covers the small DAC window (>=16B used) */
  s.SubRegionDisable = 0x00;
  s.TypeExtField     = MPU_TEX_LEVEL0;
  s.AccessPermission = MPU_REGION_FULL_ACCESS;
  s.DisableExec      = MPU_INSTRUCTION_ACCESS_DISABLE;
  s.IsShareable      = MPU_ACCESS_SHAREABLE;
  s.IsCacheable      = MPU_ACCESS_NOT_CACHEABLE;
  s.IsBufferable     = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&s);

  /* Ensure MPU update takes effect before any subsequent bus access. */
  __DSB();
  __ISB();
}
