/**
 * @file    usb_transport_cdc.c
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

#include "usb_transport_cdc.h"
#include "usbd_def.h"

#include <stdint.h>

#if defined(__has_include)
  #if __has_include("usbd_cdc_if.h")
    #include "usbd_cdc_if.h"
    #define HAS_CDC_IF 1
  #else
    #define HAS_CDC_IF 0
  #endif
#else
  #define HAS_CDC_IF 0
#endif

/* CubeMX Generate：CDC_Transmit_FS / CDC_Transmit_HS。
 * use weak declaration for ove-ride in physical application
 */
#if !HAS_CDC_IF
__attribute__((weak)) uint8_t CDC_Transmit_HS(uint8_t* Buf, uint16_t Len) { (void)Buf; (void)Len; return 1; }
#endif

int UsbTransport_CdcTx(const uint8_t* buf, uint16_t len)
{
	  if (buf == NULL || len == 0u)
	  {
		  return 0;
	  }

	  uint8_t rc = CDC_Transmit_HS((uint8_t*)buf, len);

	  if (rc == USBD_OK)
	  {
		  return 0;
	  }

	  // busy: retry later (do not treat as fatal)
	  if (rc == USBD_BUSY)
	  {
		  return -2;
	  }

	  // fail
	  return -1;
}
