/**
 * @file    usb_proto.h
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

#ifndef USR_USB_INC_USB_PROTO_H_
#define USR_USB_INC_USB_PROTO_H_

#pragma once
#include <stdint.h>
#include <stddef.h>

#include "usb_transport.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------- USB Proto Simple V1.1 ----------------
 *
 * Goal: simplest reliable binary framing for USB CDC byte-stream.
 *
 * Wire format (little-endian):
 *   SOF0 SOF1 | VER | CMD | SEQ | LEN_L LEN_H | PAYLOAD(LEN) | CRC_L CRC_H
 *   0x55 0xAA |0x01| ... |0..255|   0..2048   |     ...      | CRC16-CCITT
 *
 * CRC16/CCITT-FALSE is computed over [VER..PAYLOAD], excluding SOF and CRC.
 *
 * Notes:
 * - Receiver must support stream re-framing (USB can split/merge packets).
 * - Use SEQ to match ACK responses (host typically send-then-wait).
 */

#define USBP_SOF0 (0x55u)
#define USBP_SOF1 (0xAAu)
#define USBP_VER1 (0x01u)

/* Keep modest to simplify host implementation and avoid CDC buffering pitfalls. */
#define USBP_MAX_PAYLOAD (2048u)
#define USBP_RXBUF_SIZE  (8192u)

typedef enum {
  USBP_ST_OK = 0x00,
  USBP_ST_ERR_CRC = 0x01,
  USBP_ST_ERR_LEN = 0x02,
  USBP_ST_ERR_CMD = 0x03,
  USBP_ST_ERR_RANGE = 0x04,
  USBP_ST_ERR_BUSY = 0x05,
  USBP_ST_ERR_ADDR = 0x06,
  USBP_ST_ERR_INTERNAL = 0x0A,
} usbproto_status_t;

typedef struct {
  uint8_t  ver;
  uint8_t  cmd;
  uint8_t  seq;
  uint16_t len;
  const uint8_t* payload;
} usbproto_frame_t;

typedef void (*usbproto_rx_cb_t)(const usbproto_frame_t* frm, void* user);

void UsbProto_Init(usb_tx_fn_t tx, usbproto_rx_cb_t cb, void* user);
void UsbProto_RxFeed(const uint8_t* buf, uint16_t len);
void UsbProto_Process(uint32_t max_steps);

/* Send response (cmd|0x80) with payload. Returns 0 on success. */
int UsbProto_Send(uint8_t cmd, uint8_t seq, const void* payload, uint16_t len);

/* Convenience: ACK payload = status(1) + seq_echo(1) + optional data */
int UsbProto_SendAck(uint8_t req_cmd, uint8_t req_seq, uint8_t status, const void* data, uint16_t data_len);

#ifdef __cplusplus
}
#endif

#endif /* USR_USB_INC_USB_PROTO_H_ */
