/**
 * @file    crc16_ccitt.h
 * @brief   crc16_ccitt module public interface.
 *
 * Layer:    USR
 * Module:   USB
 *
 * Summary:
 *   - Declares the public types, constants, and APIs for the USB module.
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

#ifndef USR_USB_INC_CRC16_CCITT_H_
#define USR_USB_INC_CRC16_CCITT_H_

#pragma once

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* CRC-16/CCITT-FALSE: poly=0x1021, init=0xFFFF, refin=false, refout=false, xorout=0x0000 */
uint16_t crc16_ccitt_false(const uint8_t* data, size_t len);

/* Incremental API (convenience for stream framing): */
static inline uint16_t crc16_ccitt_false_init(void) { return 0xFFFFu; }
uint16_t crc16_ccitt_false_update(uint16_t crc, const uint8_t* data, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* USR_USB_INC_CRC16_CCITT_H_ */
