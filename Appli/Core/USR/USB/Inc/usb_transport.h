/**
 * @file    usb_transport.h
 * @brief   USB protocol interface.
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

#ifndef USR_USB_INC_USB_TRANSPORT_H_
#define USR_USB_INC_USB_TRANSPORT_H_

#pragma once
#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Transport TX: should send bytes to host (USB CDC). Return 0 on success, nonzero on busy/error. */
typedef int (*usb_tx_fn_t)(const uint8_t* buf, uint16_t len);

#ifdef __cplusplus
}
#endif

#endif /* USR_USB_INC_USB_TRANSPORT_H_ */
