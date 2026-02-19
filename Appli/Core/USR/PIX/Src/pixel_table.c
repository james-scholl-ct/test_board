/**
 * @file    pixel_table.c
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

#include "pixel_table.h"
#include "pixel_voltage.h"
#include <string.h>


/* staging buffer (active buffer is g_pix_u12 in pix_voltage.c) */
static uint16_t s_staging[PIXEL_COUNT];
static volatile pixel_table_state_t s_st;

static inline pixel_table_state_t st_get(void) { return (pixel_table_state_t)s_st; }
static inline void st_set(pixel_table_state_t v) { s_st = v; }

void PixelTable_Init(void)
{
	PixVoltage_InitDefault(); /* fills g_pix_u12 + builds g_prog_u12 + resets staging prog */

	memcpy((void*)s_staging, (const void*)g_pix_u12, sizeof(s_staging));
	PixVoltage_StageResetFromActive();

	pixel_table_state_t init = {
			.table_id = 0u,
			.crc32 = 0u,
			.fmt = PIX_VALFMT_RAW_DAC,
			.updated_cnt = 0u,
			.staging_ready = true,
			.commit_pending = false,
			.streaming = false,
	};

	st_set(init);
}

void PixelTable_FillAllRaw(uint16_t raw_u12)
{
	raw_u12 &= 0x0FFFu;

	for (uint32_t i = 0; i < (uint32_t)PIXEL_COUNT; i++)
	{
		g_pix_u12[i]  = raw_u12;
		s_staging[i]  = raw_u12;
	}

	/* rebuild both prog images cheaply by re-init + patch loop */
	PixVoltage_RebuildActiveFromPix();
	PixVoltage_StageResetFromActive();

	pixel_table_state_t st = st_get();

	st.updated_cnt = (uint16_t)PIXEL_COUNT;
	st.staging_ready = true;
	st.commit_pending = false;

	st_set(st);
}

const uint16_t* PixelTable_ActivePtr(void)
{
	return g_pix_u12;
}


const uint16_t* PixelTable_StagingPtr(void)
{
	return s_staging;
}

void PixelTable_BeginUpdate(uint32_t table_id, pix_valfmt_t fmt)
{
	/* staging starts from current active */
	memcpy((void*)s_staging, (const void*)g_pix_u12, sizeof(s_staging));

	PixVoltage_StageResetFromActive();

	pixel_table_state_t newst =	{
			.table_id = table_id,
			.crc32 = 0u,
			.fmt = fmt,
			.updated_cnt = 0u,
			.staging_ready = false,
			.commit_pending = false,
			.streaming = st_get().streaming,
	};

	st_set(newst);

}

bool PixelTable_StageSetByIndex(uint16_t idx, uint16_t raw_u12)
{
	if (idx >= PIXEL_COUNT)
	{
		return false;
	}

	raw_u12 &= 0x0FFFu;
	s_staging[idx] = raw_u12;
	PixVoltage_ApplyToStaging(idx, raw_u12);

	pixel_table_state_t st = st_get();
	if (st.updated_cnt != 0xFFFFu)
	{
		st.updated_cnt++;
	}

	st_set(st);

	return true;
}

bool PixelTable_StageWriteChunk(uint16_t idx0, uint16_t count, const uint16_t* raw_u12)
{
	if (!raw_u12)
	{
		return false;
	}

	if (((uint32_t)idx0 + (uint32_t)count) > (uint32_t)PIXEL_COUNT)
	{
		return false;
	}

	for (uint32_t i = 0; i < (uint32_t)count; i++)
	{
		uint16_t v = raw_u12[i] & 0x0FFFu;
		s_staging[idx0 + (uint16_t)i] = v;

		PixVoltage_ApplyToStaging((uint16_t)(idx0 + (uint16_t)i), v);
	}

	pixel_table_state_t st = st_get();
	uint32_t tmp = (uint32_t)st.updated_cnt + (uint32_t)count;

	st.updated_cnt = (tmp > 0xFFFFu) ? 0xFFFFu : (uint16_t)tmp;
	st_set(st);

	return true;
}

bool PixelTable_SetImmediateByIndex(uint16_t idx, uint16_t raw_u12)
{
	if (idx >= PIXEL_COUNT) return false;
	raw_u12 &= 0x0FFFu;

	pixel_table_state_t st = st_get();

	if (st.streaming)
	{
		/* STRICT RULE: active is read-only during streaming */
		s_staging[idx] = raw_u12;
		PixVoltage_ApplyToStaging(idx, raw_u12);

		st.commit_pending = true;  /* take effect at safe-point */

		if (st.updated_cnt != 0xFFFFu)
		{
			st.updated_cnt++;
		}

		st_set(st);
		return true;
	}

	/* not streaming: safe to update active immediately */
	g_pix_u12[idx] = raw_u12;
	s_staging[idx] = raw_u12;
	PixVoltage_ApplyToActive(idx, raw_u12);
	PixVoltage_ApplyToStaging(idx, raw_u12);

	if (st.updated_cnt != 0xFFFFu)
	{
		st.updated_cnt++;
	}

	st_set(st);

	return true;
}

void PixelTable_EndUpdate(uint32_t crc32)
{
	pixel_table_state_t st = st_get();
	st.crc32 = crc32;
	st.staging_ready = true;

	st_set(st);
}

void PixelTable_RequestCommit(void)
{
	pixel_table_state_t st = st_get();
	st.commit_pending = true;

	st_set(st);
}

bool PixelTable_TryCommitSafePoint(void)
{
	pixel_table_state_t st = st_get();
	if (!st.commit_pending || !st.staging_ready)
	{
		return false;
	}

	/* Apply staging -> active */
	memcpy((void*)g_pix_u12, (const void*)s_staging, sizeof(s_staging));

	/* memcpy staging prog -> active prog */
	PixVoltage_CommitStagingToActive();

	st.commit_pending = false;

	st_set(st);

	return true;
}

void PixelTable_SetStreaming(bool streaming)
{
	pixel_table_state_t st = st_get();
	st.streaming = streaming;
	st_set(st);
}

pixel_table_state_t PixelTable_GetState(void)
{
	return st_get();
}

uint16_t PixelTable_DefaultMvToRaw(int16_t mv)
{
	/* placeholder: -5000mV -> 0, +5000mV -> 4095 */
	int32_t x = (int32_t)mv;

	if (x < -5000)
	{
		x = -5000;
	}

	if (x >  5000)
	{
		x =  5000;
	}

	/* [0..10000] */
	x += 5000;

	uint32_t raw = (uint32_t)((x * 4095 + 5000) / 10000);

	if (raw > 4095u)
	{
		raw = 4095u;
	}

	return (uint16_t)raw;
}
