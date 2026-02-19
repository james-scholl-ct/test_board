/**
 * @file    pixel_voltage.h
 * @brief   Pixel pipeline interface.
 *
 * Layer:    USR
 * Module:   PIX
 *
 * Summary:
 *   - Declares the public types, constants, and APIs for the PIX module.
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

#ifndef USR_PIX_INC_PIXEL_VOLTAGE_H_
#define USR_PIX_INC_PIXEL_VOLTAGE_H_

#pragma once

#include <stdint.h>
#include "pixel_map_3072.h" /* PIXEL_COUNT */


#ifdef __cplusplus
extern "C" {
#endif

#define PIX_GRP_COUNT       			(32u)   		/* PIX_Mux_A4..A8 = 5bit */
#define K_COUNT             			(8u)    		/* DG4051 X-index */
#define GRP_COUNT           			(6u)    		/* 6 DAC groups */
#define Pix_Init_Default_Voltage		(0x0400u)		/* Initial elements default voltage in debugging process */

/* Active pixel table (u12 per global_index) */
extern uint16_t g_pix_u12[PIXEL_COUNT];

/* Active programming table: [region][pix_grp][k][dacgrp] */
extern uint16_t g_prog_u12[2][PIX_GRP_COUNT][K_COUNT][GRP_COUNT];

void PixVoltage_InitDefault(void);

/* (debug/utility) rebuild active prog by scanning all pixels */
void PixVoltage_RebuildActiveFromPix(void);

/* staging prog maintenance (for double-table) */
void PixVoltage_StageResetFromActive(void);
void PixVoltage_ApplyToActive(uint16_t idx, uint16_t raw_u12);
void PixVoltage_ApplyToStaging(uint16_t idx, uint16_t raw_u12);

/* commit: staging prog -> active prog (memcpy 6KB) */
void PixVoltage_CommitStagingToActive(void);

#ifdef __cplusplus
}
#endif


#endif /* USR_PIX_INC_PIXEL_VOLTAGE_H_ */
