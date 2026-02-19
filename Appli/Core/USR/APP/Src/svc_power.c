/**
 * @file    svc_power.c
 * @brief   svc_power module implementation.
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

#include "svc_power.h"
#include "bsp.h"

void Power_OffAll(void)
{
	BSP_PWR_SetDacMux(false);
	BSP_PWR_SetAp12v(false);
	BSP_PWR_SetAn12v(false);
	BSP_PWR_SetAn3v(false);
}

void Power_AnalogApply(bool on)
{
	if (!on)
	{
		Power_OffAll();

		return;
	}

	/* Power analog 3V first. Would add other power rails later during the debug process */
	BSP_PWR_SetAn3v(true);
}

pwr_status_t Power_ReadStatus(void)
{
	pwr_status_t s = {0};

	s.vdd3v3_ok = BSP_PWR_Vdd3v3Good();
	s.vsys_ok   = BSP_PWR_VsysGood();
	s.an3v_ok   = BSP_PWR_An3vGood();

	/* analog +/-12V has no hardware PG signals. Just set true directly here */

	s.an12_ok   = true;
	s.ap12_ok   = true;

	return s;
}
