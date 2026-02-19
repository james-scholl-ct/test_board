/**
 * @file    svc_usb_data.c
 * @brief   USB protocol implementation.
 *
 * Layer:    USR
 * Module:   USB
 *
 * Summary:
 *   - Implements the USB module behavior declared in the corresponding header(s).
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

#include "svc_usb_data.h"
#include "bsp.h"

#if defined(__has_include)
  #if __has_include("usbd_def.h")
    #include "usbd_def.h"
    #define APP_HAS_USBD 1
  #else
    #define APP_HAS_USBD 0
  #endif
#else
  #define APP_HAS_USBD 0
#endif

#if APP_HAS_USBD
extern USBD_HandleTypeDef hUsbDeviceHS __attribute__((weak));
extern USBD_HandleTypeDef hUsbDeviceFS __attribute__((weak));
static USBD_HandleTypeDef* pick_usbd(void)
{
	if ((uintptr_t)&hUsbDeviceHS != 0u)
	{
		return &hUsbDeviceHS;
	}

	if ((uintptr_t)&hUsbDeviceFS != 0u)
	{
		return &hUsbDeviceFS;
	}

	return (USBD_HandleTypeDef*)0;
}
#endif

void UsbData_Apply(bsp_usb_path_t path, bool en)
{
	BSP_USB_Enable(false);
	BSP_USB_Select(path);
	BSP_USB_Enable(en);
}

bool UsbData_IsConfigured(void)
{
#if APP_HAS_USBD
	USBD_HandleTypeDef *h = pick_usbd();
	if (!h) return false;
	return (h->dev_state == USBD_STATE_CONFIGURED);
#else
	return true; /* return if no usb-middleware stack running*/
#endif
}
