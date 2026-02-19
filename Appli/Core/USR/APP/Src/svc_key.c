/**
 * @file    svc_key.c
 * @brief   svc_key module implementation.
 *
 * Layer:    USR
 * Module:   APP
 *
 * Summary:
 *   - Implements the APP module behavior declared in the corresponding header(s).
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

#include "svc_key.h"
#include "app_cfg.h"
#include "bsp.h"

static uint16_t s_cnt;
static uint8_t  s_stable_down;
static uint32_t s_down_time;
static uint8_t  s_long_sent;

key_evt_t Key_Tick100us(uint32_t dt)
{
	(void)dt;
	bool raw = BSP_KEY_IsPressed();

	if (raw)
	{
		if (s_cnt < KEY_DEBOUNCE_TICKS)
		{
			s_cnt++;
		}
	}
	else
	{
		if (s_cnt > 0)
		{
			s_cnt--;
		}
	}

	bool deb = (s_cnt >= KEY_DEBOUNCE_TICKS);

	key_evt_t e = KEY_EVT_NONE;

	if (!s_stable_down && deb)
	{
		s_stable_down = 1;
		s_down_time = 0;
		s_long_sent = 0;

		e = KEY_EVT_DOWN;
	}
	else
	{
		if (s_stable_down && !deb)
		{
			s_stable_down = 0;

			if (!s_long_sent)
			{
				e = KEY_EVT_SHORT;
			}
			else
			{
				e = KEY_EVT_UP;
			}
		}
	}

	if (s_stable_down)
	{
		s_down_time++;

		if (!s_long_sent && s_down_time >= KEY_LONGPRESS_TICKS)
		{
			s_long_sent = 1;
			e = KEY_EVT_LONG;
		}
	}

	return e;
}
