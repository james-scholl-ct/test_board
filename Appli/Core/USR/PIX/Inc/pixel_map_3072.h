/**
 * @file    pixel_map_3072.h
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
#ifndef USR_PIX_INC_PIXEL_MAP_3072_H_
#define USR_PIX_INC_PIXEL_MAP_3072_H_

#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif


#define PIXEL_COUNT (3072u)

/*
 * g_muxword_by_global_index[] : 9-bit MUX address (packed in uint16_t)
 *   D0=A0, D1=A1, D2=A2, D3=A3, D4=A4, D5=A5, D6=A6, D7=A7, D8=A8
 * g_dacsel_by_global_index[] : FMC(A0/A1/A2) value selecting which DAC7822 channel to write
 */
extern const uint16_t g_muxword_by_global_index[PIXEL_COUNT];
extern const uint8_t  g_dacsel_by_global_index[PIXEL_COUNT];
extern const uint8_t  g_dacch_by_global_index[PIXEL_COUNT];

#ifdef __cplusplus
}
#endif

#endif /* USR_PIX_INC_PIXEL_MAP_3072_H_ */
