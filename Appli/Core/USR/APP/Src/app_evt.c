/**
 * @file    app_evt.c
 * @brief   app_evt module implementation.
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

#include "app_evt.h"
#include "app_cfg.h"
#include "stm32h7rsxx_hal.h"

static volatile uint8_t  s_head, s_tail;
static app_evt_t         s_q[APP_EVTQ_LEN];
static volatile uint32_t s_drop;

void APP_Evtq_Init(void)
{
	s_head = s_tail = 0;
	s_drop = 0;
}


static bool push_core(app_evt_t e)
{
	uint8_t n = (uint8_t)((s_head + 1u) % APP_EVTQ_LEN);

	if (n == s_tail)
	{
		s_drop++;
		return false;
	}

	s_q[s_head] = e;
	s_head = n;

	return true;
}

bool APP_Evtq_PushFromIsr(app_evt_t e)
{
	uint32_t prim = __get_PRIMASK();

	__disable_irq();

	bool ok = push_core(e);

	__set_PRIMASK(prim);

	return ok;
}

bool APP_Evtq_Push(app_evt_t e)
{
	return APP_Evtq_PushFromIsr(e);
}

bool APP_Evtq_Pop(app_evt_t *e)
{
	if (!e)
	{
		return false;
	}

	uint32_t prim = __get_PRIMASK();

	__disable_irq();

	if (s_tail == s_head)
	{
		__set_PRIMASK(prim);
		return false;
	}

	*e = s_q[s_tail];
	s_tail = (uint8_t)((s_tail + 1u) % APP_EVTQ_LEN);

	__set_PRIMASK(prim);

	return true;
}

uint32_t APP_Evtq_DropCount(void)
{
	return s_drop;
}
