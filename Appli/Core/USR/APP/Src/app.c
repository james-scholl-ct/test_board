/**
 * @file    app.c
 * @brief   app module implementation.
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

#include "app.h"
#include "app_evt.h"
#include "app_cfg.h"
#include "sys_fsm.h"
#include "indicator.h"
#include "svc_key.h"
#include "svc_pd.h"
#include "svc_usb_data.h"
#include "svc_usb_proto.h"
#include "svc_power.h"
#include "bsp.h"
#include "pixel_table.h"

static volatile uint32_t s_t6_100us = 0;
static volatile uint32_t s_t7_100us = 0;

static sys_fsm_t s_fsm;

void APP_Isr_OnTim6(void)
{
	s_t6_100us++;
}

void APP_Isr_OnTim7(void)
{
	s_t7_100us++;
}

void APP_Isr_OnExti(void)
{
	(void)APP_Evtq_PushFromIsr((app_evt_t){ .id = APP_EVT_EXTI });
}

void APP_Init(void)
{
	APP_Evtq_Init();
	IND_Init();
	SYS_Fsm_Init(&s_fsm);

	/* USB protocol + pixel table init (independent from SYS_Fsm power state) */
	UsbProtoSvc_Init();

	s_t6_100us = 0;
	s_t7_100us = 0;
}

static uint32_t consume(volatile uint32_t *src, uint32_t *last)
{
	uint32_t now = *src;
	uint32_t dt  = now - *last;

	*last = now;

	if (dt > 200u)
	{
		dt = 200u; /* no blocking */
	}

	return dt;
}

void APP_Loop(void)
{
	static uint32_t last6=0;
	static uint32_t acc_1ms = 0;
	static uint32_t acc_10ms = 0;
	static bool last_usb_cfg = false;

	uint32_t dt100us = consume(&s_t6_100us, &last6);
	if (!dt100us)
	{
		return;
	}

	/* 100us tasks: key + indicator tick */
	for (uint32_t i=0; i<dt100us; i++)
	{
		key_evt_t ke = Key_Tick100us(1);

		if (ke == KEY_EVT_DOWN)
		{
			APP_Evtq_Push( (app_evt_t){.id=APP_EVT_KEY_DOWN} );
		}

		if (ke == KEY_EVT_UP)
		{
			APP_Evtq_Push( (app_evt_t){.id=APP_EVT_KEY_UP} );
		}

		if (ke == KEY_EVT_SHORT)
		{
			APP_Evtq_Push( (app_evt_t){.id=APP_EVT_KEY_SHORT} );
		}

		if (ke == KEY_EVT_LONG)
		{
			APP_Evtq_Push( (app_evt_t){.id=APP_EVT_KEY_LONG} );
		}

		IND_Tick100us(1);
	}

	/* 1ms scheduler */
	acc_1ms += dt100us;

	if (acc_1ms >= 10u)
	{
		acc_1ms -= 10u;
		SYS_Fsm_Tick1ms(&s_fsm);
	}

	/* 10ms scheduler: PD poll + USB-CFG edge */
	acc_10ms += dt100us;
	if (acc_10ms >= 100u)
	{
		acc_10ms -= 100u;

		PD_UpdateAll(true);

		bool usb_cfg = UsbData_IsConfigured();

		if (usb_cfg != last_usb_cfg)
		{
			last_usb_cfg = usb_cfg;
			APP_Evtq_Push((app_evt_t){ .id=APP_EVT_USB_CONFIGURED, .arg=(uint8_t)(usb_cfg?1:0) });
		}
	}

	/* drain events -> FSM dispatch */
	app_evt_t e;

	while (APP_Evtq_Pop(&e))
	{
		if (e.id == APP_EVT_EXTI)
		{
			/*  10ms PD_UpdateAll  */
			continue;
		}

		SYS_Fsm_Dispatch(&s_fsm, e);
	}

	/* Apply indicator “semantic inputs” once per loop */
	pwr_status_t pw = Power_ReadStatus();
	pd_status_t  pd = PD_Get(s_fsm.active_pd);

	indicator_status_t ind = {
			.sys        = s_fsm.st,
			.warn       = s_fsm.warn,
			.fault_code = (uint16_t)s_fsm.fault,
			.digital_ok = pw.vdd3v3_ok && pw.vsys_ok,
			.analog_ok  = pw.an3v_ok && pw.an12_ok && pw.ap12_ok,
			.usb_cfg    = UsbData_IsConfigured(),
			.pd_level   = pd.level,
	};

	IND_Apply(&ind);

	/* USB protocol processing (frame parser + command handlers). */
	/* Parse USB frames (keep small to avoid blocking) */
	pixel_table_state_t st = PixelTable_GetState();
	UsbProtoSvc_Process(st.streaming ? 64u : 512u);


	/* optional: event queue overflow -> fault latch */
	if (APP_Evtq_DropCount() && s_fsm.st != SYS_FAULT_LATCH)
	{
		/* junp to fault */
		s_fsm.fault = F_SYS_EVTQ_OVERFLOW;
	}

}
