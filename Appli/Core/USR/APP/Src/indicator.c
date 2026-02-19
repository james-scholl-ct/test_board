/**
 * @file    indicator.c
 * @brief   indicator module implementation.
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

#include "indicator.h"
#include "bsp.h"
#include <string.h>

static indicator_status_t s;
static uint32_t t; /* 100us ticks */

static bool blink(uint32_t now, uint32_t on, uint32_t off)
{
	uint32_t p = on + off;

	return ((now % p) < on);
}

static void rgb(bool r,bool g,bool b){ BSP_LED_RGB(r,g,b); }
static void single(bool on){ BSP_LED_Single(on); }

void IND_Init(void)
{
	memset(&s, 0, sizeof(s));

	t = 0;

	rgb(false,false,false);
	single(false);
}

void IND_Apply(const indicator_status_t *in)
{
	if (!in)
	{
		return;
	}

	s = *in;
}

void IND_Tick100us(uint32_t dt)
{
	t += dt;

	/* ---------- Single_LED rule  ---------- */
	if (!s.digital_ok)
	{
		single(false);
	}
	else
	{
		if (s.sys == SYS_DEGRADED_ANALOG_FAULT)
		{
			single(blink(t, 1000, 9000)); /* 1Hz heartbeat */
		}
		else
		{
			if (s.sys == SYS_FAULT_LATCH)
			{
				single(false);
			}
			else
			{
				single(true);
			}
		}
	}


	/* ---------- RGB mapping ---------- */
	switch (s.sys)
	{
    	case SYS_RESET:
    		rgb(0,0,0);
    		break;

    	case SYS_WAIT_3V3: /* blue blink */
    		rgb(0, 0, blink(t,2000,8000));
    		break;

    	case SYS_PD_NVM_CHECK: /* Purple slow blink */
    		rgb(blink(t,2000,8000), 0, blink(t,2000,8000));
    		break;

    	case SYS_PD_NVM_PROMPT: /* Purple fast blink */
    		rgb(blink(t,2500,2500), 0, blink(t,2500,2500));
    		break;

    	case SYS_PD_NVM_PROGRAM: /* Purple light on */
    		rgb(1,0,1);
    		break;

    	case SYS_WAIT_ATTACH: /* yellow slow blink */
    		rgb(blink(t,2000,8000), blink(t,2000,8000), 0);
    		break;

    	case SYS_WAIT_VBUS: /* yellow fast blink */
    		rgb(blink(t,2500,2500), blink(t,2500,2500), 0);
    		break;

    	case SYS_DIGITAL_ONLY_READY: /* blue-green light on； if no-USB, blue-green slow blink */
    		if (s.usb_cfg)
    		{
    			rgb(0,1,1);
    		}
    		else
    		{
    			rgb(0, blink(t,2000,8000), blink(t,2000,8000));
    		}
    		break;

    	
    	case SYS_ANALOG_CONFIRM: 									/* cyan slow blink (confirm stage 1) */
    		rgb(0, blink(t,2000,8000), blink(t,2000,8000));
    		break;


    	case SYS_ANALOG_PWR_UP: /* white light on */
    		rgb(blink(t,2000,8000), blink(t,2000,8000), blink(t,2000,8000));
    		break;

    	case SYS_ANALOG_ON_READY: /* green light on */
    		rgb(0,1,0);
    		break;

    	case SYS_ANALOG_PWR_DOWN: /* white fast blink */
    		rgb(blink(t,2500,2500), blink(t,2500,2500), blink(t,2500,2500));
    		break;

    	case SYS_DEGRADED_ANALOG_FAULT: /* red slow blink */
    		rgb(blink(t,2000,8000), 0, 0);
    		break;

    	case SYS_FAULT_LATCH: /* red fast blink*/
		rgb(blink(t,2500,2500), 0, 0);
       		break;

    	default:
    		rgb(blink(t,2500,2500), 0, 0);
    		break;
  }
}
