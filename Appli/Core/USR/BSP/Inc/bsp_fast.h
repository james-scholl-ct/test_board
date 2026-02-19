/**
 * @file    bsp_fast.h
 * @brief   Board support package interface.
 *
 * Layer:    USR
 * Module:   BSP
 *
 * Summary:
 *   - Declares the public types, constants, and APIs for the BSP module.
 *   - Keeps hardware access and project-global configuration out of public headers unless explicitly required.
 *
 * Notes:
 *   - Keep this file focused on a single responsibility; prefer splitting if the module grows.
 *   - Avoid including heavy device headers in public headers unless it is the pin/config truth source.
 *
 * Project: DAC_SH_V1.2.8 Firmware (Pixel writer + USB control)
 *
 * Copyright:
 *   Carillon Technologies, 2026
 */

#ifndef USR_BSP_INC_BSP_FAST_H_
#define USR_BSP_INC_BSP_FAST_H_

#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "bsp.h"

#ifdef __cplusplus
extern "C" {
#endif

void BSP_FAST_Init(void);

void BSP_FAST_WriteRaw(bsp_sig_t id, bool level);
void BSP_FAST_WriteActive(bsp_sig_t id, bool active);

void BSP_FAST_DelayCycles(uint32_t cycles);
void BSP_FAST_PulseActive_cycles(bsp_sig_t id, uint32_t high_cycles);

/* High-level fast helpers */
static inline void BSP_FAST_PIX_ADDR_Latch(void)
{
	BSP_FAST_PulseActive_cycles(BSP_SIG_PIX_ADD_nSTB, 50u); /* tune later */
}

/* -------- CHG gate select (mutual exclusive) -------- */
typedef enum {
  BSP_CHG_NONE = 0,
  BSP_CHG_L,
  BSP_CHG_H,
} bsp_chg_sel_t;

/* nL/nH are active-low, so "select" means drive that n* low */
void BSP_FAST_CHG_Select(bsp_chg_sel_t sel);

/* Keep these (true pulse style) */
void BSP_FAST_DAC_LDAC_PulseAll_cycles(uint32_t high_cycles);
void BSP_FAST_DAC_CLR_Assert(bool asserted);

#ifdef __cplusplus
}
#endif

#endif /* USR_BSP_INC_BSP_FAST_H_ */
