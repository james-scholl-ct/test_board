/**
 * @file    bsp_fast.c
 * @brief   Board support package implementation.
 *
 * Layer:    USR
 * Module:   BSP
 *
 * Summary:
 *   - Implements the BSP module behavior declared in the corresponding header(s).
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

#include "bsp_fast.h"

static inline bool active_to_raw_fast(const bsp_pin_desc_t* d, bool active)
{
	const bool active_raw = (d->active_pol == BSP_ACTIVE_HIGH);

	return active ? active_raw : !active_raw;
}

void BSP_FAST_Init(void)
{
	/* Enable DWT cycle counter */
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

	DWT->CYCCNT = 0;
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static inline void bsrr_write(GPIO_TypeDef* port, uint16_t pin, bool level)
{
	if (level)
	{
		port->BSRR = (uint32_t)pin;
	}
	else
	{
		port->BSRR = ((uint32_t)pin) << 16;
	}
}

void BSP_FAST_WriteRaw(bsp_sig_t id, bool level)
{
	const bsp_pin_desc_t* d = BSP_Pin(id);

	if (!d || d->dir != BSP_DIR_OUTPUT)
	{
		return;
	}

	bsrr_write(d->port, d->pin, level);
}

void BSP_FAST_WriteActive(bsp_sig_t id, bool active)
{
	const bsp_pin_desc_t* d = BSP_Pin(id);

	if (!d || d->dir != BSP_DIR_OUTPUT)
	{
		return;
	}

	BSP_FAST_WriteRaw(id, active_to_raw_fast(d, active));
}

void BSP_FAST_DelayCycles(uint32_t cycles)
{
	const uint32_t start = DWT->CYCCNT;

	while ((DWT->CYCCNT - start) < cycles)
	{
	}

}

void BSP_FAST_PulseActive_cycles(bsp_sig_t id, uint32_t high_cycles)
{
	BSP_FAST_WriteActive(id, true);
	BSP_FAST_DelayCycles(high_cycles);
	BSP_FAST_WriteActive(id, false);
}

void BSP_FAST_CHG_Select(bsp_chg_sel_t sel)
{
	/* Mutual exclusion:
	 *  - BSP_CHG_L: nL asserted (low), nH deasserted (high)
	 *  - BSP_CHG_H: nH asserted (low), nL deasserted (high)
	 *  - BSP_CHG_NONE: both deasserted (high)
	 *
	 * BSP_FAST_WriteActive() uses active semantics from bsp.c pin table:
	 * CHG_STB_nL/nH are BSP_ACTIVE_LOW -> active=true drives LOW.
	 */
	const bool l_on = (sel == BSP_CHG_L);
	const bool h_on = (sel == BSP_CHG_H);

	BSP_FAST_WriteActive(BSP_SIG_CHG_STB_nL, l_on);
	BSP_FAST_WriteActive(BSP_SIG_CHG_STB_nH, h_on);
}

void BSP_FAST_DAC_CLR_Assert(bool asserted)
{
	BSP_FAST_WriteActive(BSP_SIG_DAC_nCLR, asserted);
}

void BSP_FAST_DAC_LDAC_PulseAll_cycles(uint32_t high_cycles)
{
	const bsp_pin_desc_t* d1 = BSP_Pin(BSP_SIG_DAC_nLDAC1);
	const bsp_pin_desc_t* d2 = BSP_Pin(BSP_SIG_DAC_nLDAC2);
	const bsp_pin_desc_t* d3 = BSP_Pin(BSP_SIG_DAC_nLDAC3);

	if (!d1 || !d2 || !d3)
	{
		return;
	}

	const bool a1 = active_to_raw_fast(d1, true);
	const bool a2 = active_to_raw_fast(d2, true);
	const bool a3 = active_to_raw_fast(d3, true);

	const bool r1 = active_to_raw_fast(d1, false);
	const bool r2 = active_to_raw_fast(d2, false);
	const bool r3 = active_to_raw_fast(d3, false);

	/* If same port (GPIOC), combine for best synch */
	if (d1->port == d2->port && d2->port == d3->port)
	{
		uint32_t set_mask = 0, rst_mask = 0;

		(a1 ? (set_mask |= d1->pin) : (rst_mask |= d1->pin));
		(a2 ? (set_mask |= d2->pin) : (rst_mask |= d2->pin));
		(a3 ? (set_mask |= d3->pin) : (rst_mask |= d3->pin));

		d1->port->BSRR = (set_mask) | (rst_mask << 16);

		BSP_FAST_DelayCycles(high_cycles);

		set_mask = rst_mask = 0;

		(r1 ? (set_mask |= d1->pin) : (rst_mask |= d1->pin));
		(r2 ? (set_mask |= d2->pin) : (rst_mask |= d2->pin));
		(r3 ? (set_mask |= d3->pin) : (rst_mask |= d3->pin));

		d1->port->BSRR = (set_mask) | (rst_mask << 16);
	}
	else
	{
		BSP_FAST_WriteRaw(BSP_SIG_DAC_nLDAC1, a1);
		BSP_FAST_WriteRaw(BSP_SIG_DAC_nLDAC2, a2);
		BSP_FAST_WriteRaw(BSP_SIG_DAC_nLDAC3, a3);
		BSP_FAST_DelayCycles(high_cycles);
		BSP_FAST_WriteRaw(BSP_SIG_DAC_nLDAC1, r1);
		BSP_FAST_WriteRaw(BSP_SIG_DAC_nLDAC2, r2);
		BSP_FAST_WriteRaw(BSP_SIG_DAC_nLDAC3, r3);
	}
}
