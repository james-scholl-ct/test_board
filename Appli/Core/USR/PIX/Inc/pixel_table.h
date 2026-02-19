/**
 * @file    pixel_table.h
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

#ifndef USR_PIX_INC_PIXEL_TABLE_H_
#define USR_PIX_INC_PIXEL_TABLE_H_

#pragma once

#include <stdint.h>
#include <stdbool.h>


#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  PIX_VALFMT_MV_SIGNED = 0,  /* payload value is int16_t mV */
  PIX_VALFMT_RAW_DAC   = 1,  /* payload value is uint16_t raw DAC code (u12 used) */
} pix_valfmt_t;

typedef struct {
  uint32_t table_id;         /* host-defined */
  uint32_t crc32;            /* optional */
  pix_valfmt_t fmt;          /* how staging was written */
  uint16_t updated_cnt;      /* diagnostics */
  bool staging_ready;        /* staging has valid image */
  bool commit_pending;       /* waiting for safe-point commit */
  bool streaming;            /* kernel is running (active must NOT be modified mid-frame) */
} pixel_table_state_t;

void PixelTable_Init(void);

/* Fill both active + staging with same raw code (e.g., 0V midscale). */
void PixelTable_FillAllRaw(uint16_t raw_u12);

/* -------- Active access (read-only for writer) -------- */
const uint16_t* PixelTable_ActivePtr(void);

/* Read-only staging pointer for CRC/checks during USB update. */
const uint16_t* PixelTable_StagingPtr(void);

/* -------- Staging update API (USB) -------- */
void PixelTable_BeginUpdate(uint32_t table_id, pix_valfmt_t fmt);

/* Set single pixel in staging (by index). Returns false if out-of-range. */
bool PixelTable_StageSetByIndex(uint16_t idx, uint16_t raw_u12);

/* Bulk write sequential chunk: staging[idx0 + i] = raw[i]. Returns false if range invalid. */
bool PixelTable_StageWriteChunk(uint16_t idx0, uint16_t count, const uint16_t* raw_u12);

/* "Immediate" API used by stream commands:
 *  - if streaming==true : write staging only, request commit (takes effect at next safe-point)
 *  - if streaming==false: update both active+staging immediately
 */
bool PixelTable_SetImmediateByIndex(uint16_t idx, uint16_t raw_u12);

/* Mark staging as ready. crc32 optional (0 if not used). */
void PixelTable_EndUpdate(uint32_t crc32);

/* Request commit; actual apply occurs only in PixelTable_TryCommitSafePoint(). */
void PixelTable_RequestCommit(void);

/* Safe-point commit:
 *  - must be called by DACSH Kernel at frame/polarity boundary
 *  - applies staging -> active atomically (memcpy) and swaps prog buffer (memcpy)
 */
bool PixelTable_TryCommitSafePoint(void);

/* Called by SYS_FSM when kernel starts/stops. */
void PixelTable_SetStreaming(bool streaming);

/* Debug/status */
pixel_table_state_t PixelTable_GetState(void);

/* Utility conversion (placeholder; keep compatible with existing host tools). */
uint16_t PixelTable_DefaultMvToRaw(int16_t mv);

#ifdef __cplusplus
}
#endif

#endif /* USR_PIX_INC_PIXEL_TABLE_H_ */
