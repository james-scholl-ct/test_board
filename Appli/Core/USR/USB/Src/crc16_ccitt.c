/**
 * @file    crc16_ccitt.c
 * @brief   crc16_ccitt module implementation.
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


#include "crc16_ccitt.h"

uint16_t crc16_ccitt_false(const uint8_t* data, size_t len)
{
	return crc16_ccitt_false_update(0xFFFFu, data, len);
}

uint16_t crc16_ccitt_false_update(uint16_t crc, const uint8_t* data, size_t len)
{
	for (size_t i = 0; i < len; i++)
	{
		crc ^= (uint16_t)data[i] << 8;

		for (uint8_t b = 0; b < 8; b++)
		{
			if (crc & 0x8000u)
			{
				crc = (uint16_t)((crc << 1) ^ 0x1021u);
			}
			else
			{
				crc = (uint16_t)(crc << 1);
			}
		}
  }

  return crc;
}
