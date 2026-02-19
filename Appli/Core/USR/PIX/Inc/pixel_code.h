/**
 * @file    pixel_code.h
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

#ifndef USR_PIX_INC_PIXEL_CODE_H_
#define USR_PIX_INC_PIXEL_CODE_H_

#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif


#define PIXCODE_CONN_COUNT (40u)
#define PIXCODE_PIN_MAX (80u)
#define PIXCODE_INVALID_IDX (0xFFFFu)
#define PIXCODE_PIXEL_COUNT (3072u)				/* Total pixels in this design (global index range: 0..3071). */


/* Optional init hook (kept for API stability and future use for self-checks). */
void PixelCode_Init(void);

uint16_t PixelCode_ToIndex(uint16_t pixcode_u16);
uint32_t PixelCode_Crc32(void);
uint32_t PixelCode_Version(void);

#ifdef __cplusplus
}
#endif

#endif /* USR_PIX_INC_PIXEL_CODE_H_ */
