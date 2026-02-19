/**
 * @file    usb_proto.c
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


#include "usb_proto.h"

#include <string.h>

#include "crc16_ccitt.h"

/* Simple stream re-framing using SOF + LEN + CRC16.
 *
 * This parser is designed for USB CDC byte-stream (may merge/split packets).
 */

/* --------------------------------------------------------------------------
 * Re-framing strategy
 *
 * Transport: USB CDC is a byte stream. Reads may merge frames or split frames.
 * Parser:
 * - Search for SOF = 0x55 0xAA
 * - Read fixed header (VER/CMD/SEQ/LEN)
 * - Wait until (header + payload + CRC16) is available
 * - Validate CRC16/CCITT-FALSE over [VER..PAYLOAD]
 * - Dispatch a complete frame to the command handler
 *
 * Error recovery:
 * - On CRC failure, discard one byte and restart SOF search.
 * - On invalid length, discard one byte and restart SOF search.
 *
 * Timing:
 * - Processing is bounded by UsbProto_Process(max_bytes) to avoid long blocking.
 * -------------------------------------------------------------------------- */

typedef struct {
  uint8_t buf[USBP_RXBUF_SIZE];
  uint32_t wr;
  uint32_t rd;
} rb_t;

static rb_t s_rb;
static usb_tx_fn_t s_tx;
static usbproto_rx_cb_t s_cb;
static void* s_user;

static uint32_t rb_used(const rb_t* rb)
{
	return (rb->wr - rb->rd);
}

static uint8_t rb_peek(const rb_t* rb, uint32_t off)
{
	return rb->buf[(rb->rd + off) % USBP_RXBUF_SIZE];
}

static void rb_drop(rb_t* rb, uint32_t n)
{
	rb->rd += n;
}

static void rb_write(rb_t* rb, const uint8_t* p, uint32_t n)
{
	for (uint32_t i = 0; i < n; i++)
	{
		rb->buf[rb->wr % USBP_RXBUF_SIZE] = p[i];
		rb->wr++;

		/* Overrun: drop oldest data. This should not happen with reasonable max_steps.
		 * If it does, the firmware prefer resync rather than deadlock.    					*/
		if (rb_used(rb) >= USBP_RXBUF_SIZE)
		{
			rb->rd = rb->wr - (USBP_RXBUF_SIZE - 1u);
		}

	}
}

void UsbProto_Init(usb_tx_fn_t tx, usbproto_rx_cb_t cb, void* user)
{
	memset(&s_rb, 0, sizeof(s_rb));

	s_tx = tx;
	s_cb = cb;
	s_user = user;
}

void UsbProto_RxFeed(const uint8_t* buf, uint16_t len)
{
	if (!buf || len == 0)
	{
		return;
	}

	rb_write(&s_rb, buf, len);
}

static int send_frame(uint8_t cmd, uint8_t seq, const void* payload, uint16_t len)
{
	if (!s_tx) return -1;

	if (len > USBP_MAX_PAYLOAD)
	{
		return -2;
	}

	/* Header: SOF(2) VER(1) CMD(1) SEQ(1) LEN(2) */
	uint8_t hdr[7];

	hdr[0] = USBP_SOF0;
	hdr[1] = USBP_SOF1;
	hdr[2] = USBP_VER1;
	hdr[3] = cmd;
	hdr[4] = seq;
	hdr[5] = (uint8_t)(len & 0xFFu);
	hdr[6] = (uint8_t)((len >> 8) & 0xFFu);

	/* CRC over [VER..PAYLOAD] */
	uint16_t crc = crc16_ccitt_false_init();

	/* VER..LEN */
	crc = crc16_ccitt_false_update(crc, &hdr[2], 5u);

	if (len && payload)
	{
		crc = crc16_ccitt_false_update(crc, (const uint8_t*)payload, len);
	}

	uint8_t crc_le[2] = {(uint8_t)(crc & 0xFFu), (uint8_t)((crc >> 8) & 0xFFu)};

	/* TX in 3 chunks to avoid needing a large contiguous buffer. */
	if (s_tx(hdr, (uint16_t)sizeof(hdr)) != 0)
	{
		return -3;
	}

	if (len && payload)
	{
		if (s_tx((const uint8_t*)payload, len) != 0)
		{
			return -3;
		}
	}

	if (s_tx(crc_le, 2u) != 0)
	{
		return -3;
	}

	return 0;
}

int UsbProto_Send(uint8_t cmd, uint8_t seq, const void* payload, uint16_t len)
{
	return send_frame(cmd, seq, payload, len);
}

int UsbProto_SendAck(uint8_t req_cmd, uint8_t req_seq, uint8_t status, const void* data, uint16_t data_len)
{
	uint8_t tmp[2 + USBP_MAX_PAYLOAD];

	if (data_len > USBP_MAX_PAYLOAD)
	{
		return -2;
	}

	tmp[0] = status;
	tmp[1] = req_seq;

	if (data_len && data)
	{
		memcpy(&tmp[2], data, data_len);
	}

	return send_frame((uint8_t)(req_cmd | 0x80u), req_seq, tmp, (uint16_t)(2u + data_len));
}

void UsbProto_Process(uint32_t max_steps)
{
	/* Each loop consumes at least one byte (drop) or a whole frame.
	 * max_steps protects main loop from being stuck here.
	 */
	while (max_steps--)
	{
		uint32_t used = rb_used(&s_rb);

		if (used < 2u)
		{
			return;
		}

		/* Find SOF */
		if (rb_peek(&s_rb, 0) != USBP_SOF0 || rb_peek(&s_rb, 1) != USBP_SOF1)
		{
			rb_drop(&s_rb, 1u);

			continue;
		}

		/* Need fixed header: 7 bytes */
		if (used < 7u)
		{
			return;
		}

		uint8_t ver = rb_peek(&s_rb, 2);
		uint8_t cmd = rb_peek(&s_rb, 3);
		uint8_t seq = rb_peek(&s_rb, 4);
		uint16_t len = (uint16_t)rb_peek(&s_rb, 5) | ((uint16_t)rb_peek(&s_rb, 6) << 8);

		if (ver != USBP_VER1 || len > USBP_MAX_PAYLOAD)
		{
			/* Bad header, resync by dropping first byte of SOF */
			rb_drop(&s_rb, 1u);

			continue;
		}

		uint32_t frame_len = 7u + (uint32_t)len + 2u;
		if (used < frame_len)
		{
			return;
		}

		/* Copy payload into a contiguous buffer for CRC and callback */
		static uint8_t s_payload[USBP_MAX_PAYLOAD];

		for (uint16_t i = 0; i < len; i++)
		{
			s_payload[i] = rb_peek(&s_rb, 7u + i);
		}

		uint16_t rx_crc = (uint16_t)rb_peek(&s_rb, 7u + len) | ((uint16_t)rb_peek(&s_rb, 7u + len + 1u) << 8);

		uint16_t crc = crc16_ccitt_false_init();

		/* CRC over VER..LEN (5 bytes) */
		uint8_t hdr_part[5] = {ver, cmd, seq, (uint8_t)(len & 0xFFu), (uint8_t)((len >> 8) & 0xFFu)};
		crc = crc16_ccitt_false_update(crc, hdr_part, sizeof(hdr_part));

		if (len)
		{
			crc = crc16_ccitt_false_update(crc, s_payload, len);
		}

		if (crc != rx_crc)
		{
			/* Drop SOF0 and resync */
			rb_drop(&s_rb, 1u);

			continue;
		}

		/* Valid frame. Consume it and dispatch. */
		rb_drop(&s_rb, frame_len);

		if (s_cb)
		{
			usbproto_frame_t frm;

			frm.ver = ver;
			frm.cmd = cmd;
			frm.seq = seq;
			frm.len = len;
			frm.payload = (len ? s_payload : NULL);

			s_cb(&frm, s_user);
		}
	}
}
