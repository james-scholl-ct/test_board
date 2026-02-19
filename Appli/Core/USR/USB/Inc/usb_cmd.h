/**
 * @file    usb_cmd.h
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

#ifndef USR_USB_INC_USB_CMD_H_
#define USR_USB_INC_USB_CMD_H_

#pragma once

#include <stdint.h>
#include "usb_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Supported commands:
 *   0x01 PING
 *   0x10 SET_PIXELS_BY_ADDR16    payload: [addr_u16, volt_u16]*N  (addr low12)
 *   0x12 SET_PIXELS_BY_INDEX     payload: [idx_u16,  volt_u16]*N
 *   0x14 SET_PIXELS_BY_PIXCODE16 payload: [pixcode_u16, volt_u16]*N  (pixcode=(conn_id<<8)|pin)
 *   0x30 GET_MAP_INFO            payload: empty
 */
void UsbCmd_Init(void);
void UsbCmd_HandleFrame(const usbproto_frame_t* frm, void* user);

#ifdef __cplusplus
}
#endif

#endif /* USR_USB_INC_USB_CMD_H_ */
