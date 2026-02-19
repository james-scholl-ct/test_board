/**
 * @file    usb_cmd.c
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


#include "usb_cmd.h"
#include <string.h>
#include "pixel_map_3072.h"
#include "pixel_table.h"
#include "pixel_code.h"


#define ADDR_LUT_SIZE (4096u)
#define INVALID_IDX   (0xFFFFu)

static uint16_t s_addr12_to_idx[ADDR_LUT_SIZE];
static uint32_t s_addr_map_crc32 = 0u;

static uint16_t u16_le(const uint8_t* p)
{
	return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static void put_u32_le(uint8_t* p, uint32_t v)
{
	p[0] = (uint8_t)(v & 0xFFu);
	p[1] = (uint8_t)((v >> 8) & 0xFFu);
	p[2] = (uint8_t)((v >> 16) & 0xFFu);
	p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

/* tiny crc32 */
static uint32_t crc32_ieee_update(uint32_t crc, const uint8_t* data, size_t len)
{
	crc = ~crc;
	for (size_t i = 0; i < len; i++)
	{
		crc ^= data[i];
		for (uint8_t b = 0; b < 8; b++)
		{
			uint32_t mask = (uint32_t)-(int32_t)(crc & 1u);
			crc = (crc >> 1) ^ (0xEDB88320u & mask);
		}
	}

	return ~crc;
}

void UsbCmd_Init(void)
{
	PixelCode_Init();

	for (uint32_t i = 0; i < ADDR_LUT_SIZE; i++)
	{
		s_addr12_to_idx[i] = INVALID_IDX;
	}

	uint32_t crc = 0u;
	for (uint16_t idx = 0; idx < PIXEL_COUNT; idx++)
	{
		uint16_t mux = (uint16_t)(g_muxword_by_global_index[idx] & 0x01FFu);
		uint16_t ds  = (uint16_t)(g_dacsel_by_global_index[idx] & 0x07u);
		uint16_t addr12 = (uint16_t)((ds << 9) | mux);

		if (s_addr12_to_idx[addr12] == INVALID_IDX)
		{
			s_addr12_to_idx[addr12] = idx;
		}

		uint8_t tmp[4];
		tmp[0] = (uint8_t)(addr12 & 0xFFu);
		tmp[1] = (uint8_t)((addr12 >> 8) & 0xFFu);
		tmp[2] = (uint8_t)(idx & 0xFFu);
		tmp[3] = (uint8_t)((idx >> 8) & 0xFFu);
		crc = crc32_ieee_update(crc, tmp, sizeof(tmp));
	}

	s_addr_map_crc32 = crc;
}

static void handle_ping(const usbproto_frame_t* frm)
{
	/* Version1.2.8 */
	uint16_t fw = 0x0128;

	UsbProto_SendAck(frm->cmd, frm->seq, USBP_ST_OK, &fw, sizeof(fw));
}

static void handle_map_info(const usbproto_frame_t* frm)
{
	/* return 5x u32:
	 *  [0]=addr12_crc32
	 *  [1]=addr12_version(1)
	 *  [2]=pixcode_crc32
	 *  [3]=pixcode_version(1)
	 *  [4]=(conn_count<<16)|pin_max
	 */

	uint8_t out[20];

	put_u32_le(&out[0],  s_addr_map_crc32);
	put_u32_le(&out[4],  1u);
	put_u32_le(&out[8],  PixelCode_Crc32());
	put_u32_le(&out[12], PixelCode_Version());
	put_u32_le(&out[16], ((uint32_t)PIXCODE_CONN_COUNT << 16) | (uint32_t)PIXCODE_PIN_MAX);

	UsbProto_SendAck(frm->cmd, frm->seq, USBP_ST_OK, out, sizeof(out));
}

static void handle_set_by_index(const usbproto_frame_t* frm)
{
	if ((frm->len % 4u) != 0u)
	{
		UsbProto_SendAck(frm->cmd, frm->seq, USBP_ST_ERR_LEN, NULL, 0);
		return;
	}

	uint16_t applied = 0u;

	const uint8_t* p = frm->payload;

	uint32_t n = frm->len / 4u;

	for (uint32_t i = 0; i < n; i++)
	{
		uint16_t idx = u16_le(&p[i * 4u + 0u]) & 0x7FFFu;
		uint16_t raw = u16_le(&p[i * 4u + 2u]) & 0x0FFFu;

		if (idx < PIXEL_COUNT)
		{
			(void)PixelTable_SetImmediateByIndex(idx, raw);
			applied++;
		}
	}

	uint8_t out[2] = {	(uint8_t)(applied & 0xFFu),
		  	  	  	  	(uint8_t)((applied >> 8) & 0xFFu)
  	  	  	  	   	 };

	UsbProto_SendAck(frm->cmd, frm->seq, USBP_ST_OK, out, sizeof(out));
}


static void handle_set_by_addr16(const usbproto_frame_t* frm)
{
	if ((frm->len % 4u) != 0u)
	{
		UsbProto_SendAck(frm->cmd, frm->seq, USBP_ST_ERR_LEN, NULL, 0);
		return;
	}

	uint16_t applied = 0u, bad = 0u;
	const uint8_t* p = frm->payload;
	uint32_t n = frm->len / 4u;

	for (uint32_t i = 0; i < n; i++)
	{
		uint16_t addr12 = (uint16_t)(u16_le(&p[i * 4u + 0u]) & 0x0FFFu);
		uint16_t raw    = (uint16_t)(u16_le(&p[i * 4u + 2u]) & 0x0FFFu);
		uint16_t idx    = s_addr12_to_idx[addr12];
		if (idx != INVALID_IDX)
		{
			(void)PixelTable_SetImmediateByIndex(idx, raw);
			applied++;
		}
		else
		{
			bad++;
		}
	}

	uint8_t out[4] = 	{ 	(uint8_t)(applied & 0xFFu),
		  	  	  	  		(uint8_t)((applied >> 8) & 0xFFu),
							(uint8_t)(bad & 0xFFu),
							(uint8_t)((bad >> 8) & 0xFFu)
  	  	  	  	  		};

	UsbProto_SendAck(frm->cmd, frm->seq, bad ? USBP_ST_ERR_ADDR : USBP_ST_OK, out, sizeof(out));

}

static void handle_set_by_pixcode16(const usbproto_frame_t* frm)
{
	if ((frm->len % 4u) != 0u)
	{
		UsbProto_SendAck(frm->cmd, frm->seq, USBP_ST_ERR_LEN, NULL, 0);
		return;
	}

	uint16_t applied = 0u, bad = 0u;
	const uint8_t* p = frm->payload;
	uint32_t n = frm->len / 4u;

	for (uint32_t i = 0; i < n; i++)
	{
		uint16_t pixcode = u16_le(&p[i * 4u + 0u]);
		uint16_t raw     = (uint16_t)(u16_le(&p[i * 4u + 2u]) & 0x0FFFu);
		uint16_t idx     = PixelCode_ToIndex(pixcode);

		if (idx != PIXCODE_INVALID_IDX)
		{
			(void)PixelTable_SetImmediateByIndex(idx, raw);
			applied++;
		}
		else
		{
			bad++;
		}

	}

	uint8_t out[4] = {	(uint8_t)(applied & 0xFFu),
		  	  	  	  	(uint8_t)((applied >> 8) & 0xFFu),
						(uint8_t)(bad & 0xFFu),
						(uint8_t)((bad >> 8) & 0xFFu)
  	  	  	  	   	 };

	UsbProto_SendAck(frm->cmd, frm->seq, bad ? USBP_ST_ERR_ADDR : USBP_ST_OK, out, sizeof(out));
}

void UsbCmd_HandleFrame(const usbproto_frame_t* frm, void* user)
{
	(void)user;

	if (!frm)
	{
		return;
	}

	switch (frm->cmd)
	{
    	case 0x01:
    		handle_ping(frm);
    		break;

    	case 0x10:
    		handle_set_by_addr16(frm);
    		break;

    	case 0x12:
    		handle_set_by_index(frm);
    		break;

    	case 0x14:
    		handle_set_by_pixcode16(frm);
    		break;

    	case 0x30:
    		handle_map_info(frm);
    		break;

    	default:
    		UsbProto_SendAck(frm->cmd, frm->seq, USBP_ST_ERR_CMD, NULL, 0);
    		break;
	}
}
