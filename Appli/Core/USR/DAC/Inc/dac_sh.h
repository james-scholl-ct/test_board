/**
 * @file    dac_sh.h
 * @brief   DAC control interface.
 *
 * Layer:    USR
 * Module:   DAC
 *
 * Summary:
 *   - Declares the public types, constants, and APIs for the DAC module.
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

#ifndef USR_DAC_INC_DAC_SH_H_
#define USR_DAC_INC_DAC_SH_H_

#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  DACSH_GRP_DAC1A = 0,
  DACSH_GRP_DAC2A = 1,
  DACSH_GRP_DAC3A = 2,
  DACSH_GRP_DAC1B = 3,
  DACSH_GRP_DAC2B = 4,
  DACSH_GRP_DAC3B = 5,
  DACSH_GRP_COUNT = 6
} dacsh_grp_t;

typedef enum { DACSH_L = 0, DACSH_H = 1 } dacsh_region_t;

typedef enum { DACSH_CHG_NONE = 0, DACSH_CHG_L, DACSH_CHG_H } dacsh_chg_t;

void DAC_SH_Init(void);

uint32_t DAC_SH_CyclesPerUs(void);
uint32_t DAC_SH_NowCycles(void);
void     DAC_SH_DelayUntil(uint32_t deadline_cycles);

void DAC_SH_EnterStreamMode(void);
void DAC_SH_ExitStreamMode(void);

/* mux-word: [2:0]=k, [3]=region, [8:4]=pix_grp */
uint16_t DAC_SH_BuildMuxWord(uint8_t k, dacsh_region_t region, uint8_t pix_grp);

/* t0 origin for 1.5us law */
void DAC_SH_WriteMuxWord(uint16_t muxword);

/* 12-bit input register write (no latch) */
void DAC_SH_WriteDac(dacsh_grp_t grp, uint16_t code_u12);

/* pulse all LDAC pins synchronously */
void DAC_SH_LdacPulseAll_cycles(uint32_t active_cycles);

void DAC_SH_DacClrAssert(bool asserted);
void DAC_SH_CHG_Select(dacsh_chg_t sel);
void DAC_SH_SetPolarityPos(bool pos);

#ifdef __cplusplus
}
#endif


#endif /* USR_DAC_INC_DAC_SH_H_ */
