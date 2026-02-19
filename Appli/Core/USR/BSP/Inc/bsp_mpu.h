/**
 * @file    bsp_mpu.h
 * @brief   BSP MPU patch helpers (post CubeMX-generated MPU_Config()).
 *
 * This module configures MPU regions that are board-/system-specific but are
 * not generated (or not preserved) by CubeMX code generation.
 *
 * In this file it is used to mark the FMC Bank1 window (0x60000000) that
 * drives the parallel DAC7822 bus as Device-like memory (non-cacheable,
 * non-bufferable, execute-never) to guarantee correct bus semantics.
 *
 * Layer:
 *   USR / BSP
 *
 * Usage:
 *   Call BSP_MPU_ConfigFmcDacWindow() immediately after the CubeMX-generated
 *   MPU_Config() (and before timing-critical FMC transactions).
 *
 * Project:   DAC_SH_V1.2.8 Firmware (Pixel writer + USB control)
 *
 * Copyright:
 *   Carillon Technologies, 2026
 */

#ifndef USR_BSP_INC_BSP_MPU_H_
#define USR_BSP_INC_BSP_MPU_H_

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Configure MPU region for FMC Bank1 window used as 16-bit parallel DAC bus.
 *
 * This configures a small MPU region at 0x60000000 as Device-like:
 *   - Full access
 *   - Execute never (XN)
 *   - Non-cacheable
 *   - Non-bufferable
 *   - Shareable
 *
 * Safe to call after MPU has already been enabled.
 */
void BSP_MPU_ConfigFmcDacWindow(void);

#ifdef __cplusplus
}
#endif

#endif /* USR_BSP_INC_BSP_MPU_H_ */
