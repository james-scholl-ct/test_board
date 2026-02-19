/**
 * @file    svc_usb_proto.c
 * @brief   USB protocol implementation.
 *
 * Layer:    USR
 * Module:   USB/Protocol
 *
 * Summary:
 *   - Implements the USB/Protocol module behavior declared in the corresponding header(s).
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

#include "svc_usb_proto.h"
#include "usb_proto.h"
#include "usb_cmd.h"
#include "usb_transport_cdc.h"
#include "pixel_table.h"

void UsbProtoSvc_Init(void)
{
	PixelTable_Init();
	UsbCmd_Init();
	UsbProto_Init(UsbTransport_CdcTx, UsbCmd_HandleFrame, 0);
}

void UsbProtoSvc_RxFeed(const uint8_t* buf, uint16_t len)
{
	UsbProto_RxFeed(buf, len);
}

void UsbProtoSvc_Process(uint32_t max_steps)
{
	/* PixelTable commit must be done by DACSH Kernel at safe point. */
	UsbProto_Process(max_steps);
}
