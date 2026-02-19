/**
 * @file    svc_usb_proto.h
 * @brief   USB protocol interface.
 *
 * Layer:    USR
 * Module:   USB/Protocol
 *
 * Summary:
 *   - Declares the public types, constants, and APIs for the USB/Protocol module.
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
#ifndef USR_APP_INC_SVC_USB_PROTO_H_
#define USR_APP_INC_SVC_USB_PROTO_H_

#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void UsbProtoSvc_Init(void);

/* feed RX bytes from USB CDC receive callback */
void UsbProtoSvc_RxFeed(const uint8_t* buf, uint16_t len);

/* call in main loop */
void UsbProtoSvc_Process(uint32_t max_steps);

#ifdef __cplusplus
}

#endif

#endif  /* USR_APP_INC_SVC_USB_PROTO_H_ */
