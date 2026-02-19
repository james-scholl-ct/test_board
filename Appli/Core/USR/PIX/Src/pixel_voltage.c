/**
 * @file    pixel_voltage.c
 * @brief   Pixel pipeline implementation.
 *
 * Layer:    USR
 * Module:   PIX
 *
 * Summary:
 *   - Implements the PIX module behavior declared in the corresponding header(s).
 *   - Assumes compile-time configuration is provided by the project build and included headers.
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

#include "pixel_voltage.h"
#include "pixel_table.h"
#include "pixel_map_3072.h"
#include <string.h>
#include <stdbool.h>


/* Active (writer reads g_prog_u12 only) */
uint16_t g_pix_u12[PIXEL_COUNT];
uint16_t g_prog_u12[2][PIX_GRP_COUNT][K_COUNT][GRP_COUNT];

/* staging prog image */
static uint16_t s_prog_staging[2][PIX_GRP_COUNT][K_COUNT][GRP_COUNT];

static inline bool decode_idx(uint16_t idx, uint8_t* region, uint8_t* pix_grp, uint8_t* k, uint8_t* dacgrp)
{
	if (idx >= PIXEL_COUNT)
	{
		return false;
	}

	const uint16_t mux = (uint16_t)(g_muxword_by_global_index[idx] & 0x01FFu);

	/* Assumption aligned with your Kernel spec:
	 * - A0..A2 : k (0..7)
	 * - A3     : region/bank (0=L, 1=H)
	 * - A4..A8 : pix_grp (0..31)
	 */
	const uint8_t kk   = (uint8_t)(mux & 0x07u);
	const uint8_t rr   = (uint8_t)((mux >> 3) & 0x01u);
	const uint8_t grp  = (uint8_t)((mux >> 4) & 0x1Fu);

	const uint8_t dg   = (uint8_t)(g_dacch_by_global_index[idx] & 0xFFu);

	if (kk >= K_COUNT)
	{
		return false;
	}
	if (grp >= PIX_GRP_COUNT)
	{
		return false;
	}
	if (dg >= GRP_COUNT)
	{
		return false;
	}


	if (region)
	{
		*region  = rr;
	}
	if (pix_grp)
	{
		*pix_grp = grp;
	}
	if (k)
	{
		*k	= kk;
	}

	if (dacgrp)
	{
		*dacgrp  = dg;
	}

	return true;
}

static inline void prog_set(uint16_t out[2][PIX_GRP_COUNT][K_COUNT][GRP_COUNT], uint16_t idx, uint16_t raw_u12)
{
	uint8_t r,g,k,d;

	if (!decode_idx(idx, &r, &g, &k, &d))
	{
		return;
	}

	out[r][g][k][d] = (uint16_t)(raw_u12 & 0x0FFFu);
}

void PixVoltage_InitDefault(void)
{
	/* default: midscale */
	for (uint16_t i = 0; i < (uint16_t)PIXEL_COUNT; i++)
	{
		g_pix_u12[i] = Pix_Init_Default_Voltage;
	}

	/* build active prog by scanning all pixels once */
	memset((void*)g_prog_u12, 0, sizeof(g_prog_u12));

	for (uint16_t idx = 0; idx < (uint16_t)PIXEL_COUNT; idx++)
	{
		prog_set(g_prog_u12, idx, g_pix_u12[idx]);
	}

	/* staging starts identical to active */
	memcpy((void*)s_prog_staging, (const void*)g_prog_u12, sizeof(g_prog_u12));
}


void PixVoltage_RebuildActiveFromPix(void)
{
	memset((void*)g_prog_u12, 0, sizeof(g_prog_u12));

	for (uint16_t idx = 0; idx < (uint16_t)PIXEL_COUNT; idx++)
	{
		prog_set(g_prog_u12, idx, g_pix_u12[idx]);
	}
}

void PixVoltage_StageResetFromActive(void)
{
	memcpy((void*)s_prog_staging, (const void*)g_prog_u12, sizeof(g_prog_u12));
}

void PixVoltage_ApplyToActive(uint16_t idx, uint16_t raw_u12)
{
	prog_set(g_prog_u12, idx, raw_u12);
}

void PixVoltage_ApplyToStaging(uint16_t idx, uint16_t raw_u12)
{
	prog_set(s_prog_staging, idx, raw_u12);
}

void PixVoltage_CommitStagingToActive(void)
{
	memcpy((void*)g_prog_u12, (const void*)s_prog_staging, sizeof(g_prog_u12));
}
