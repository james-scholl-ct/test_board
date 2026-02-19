/**
 * @file    svc_usb_data.h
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

#ifndef USR_APP_INC_SVC_USB_DATA_H_
#define USR_APP_INC_SVC_USB_DATA_H_

#pragma once

#include <stdbool.h>
#include "bsp.h"

#ifdef __cplusplus
extern "C" {
#endif

void UsbData_Apply(bsp_usb_path_t path, bool en);
bool UsbData_IsConfigured(void);

#ifdef __cplusplus
}

#endif

#endif /* USR_APP_INC_SVC_USB_DATA_H_ */
