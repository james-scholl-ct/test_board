/**
 * @file    dac_sh.c
 * @brief   DAC control implementation.
 *
 * Layer:    USR
 * Module:   DAC
 *
 * Summary:
 *   - Implements the DAC module behavior declared in the corresponding header(s).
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
#include "bsp.h"
#include "stm32h7rsxx.h"
#include "dac_sh.h"


/* FMC Bank1 base for 16-bit */
#define DACSH_FMC_BASE   (0x60000000u)

/* a0a2 values match project decision: {1,2,3,5,6,7} */
static const uint8_t s_grp_to_a0a2[DACSH_GRP_COUNT] = {
		0x01u, /* 001 */
		0x02u, /* 010 */
		0x03u, /* 011 */
		0x05u, /* 101 */
		0x06u, /* 110 */
		0x07u, /* 111 */
};

static inline volatile uint16_t* fmc16(uint8_t a0a2)
{
	/* 16-bit FMC: CPU A1->FMC_A0, so shift by 1 */
	return (volatile uint16_t*)(DACSH_FMC_BASE + (((uint32_t)(a0a2 & 0x07u)) << 1));
}

void DAC_SH_Init(void)
{
	/* enables DWT, sets fast GPIO defaults */
	BSP_FAST_Init();
}

uint32_t DAC_SH_CyclesPerUs(void)
{
	return (uint32_t)(SystemCoreClock / 1000000u);
}

uint32_t DAC_SH_NowCycles(void)
{
	return (uint32_t)DWT->CYCCNT;
}

void DAC_SH_DelayUntil(uint32_t deadline_cycles)
{
	while ((int32_t)((uint32_t)DWT->CYCCNT - deadline_cycles) < 0)
	{
	}
}

void DAC_SH_EnterStreamMode(void)
{
	BSP_FAST_CHG_Select(BSP_CHG_NONE);
	BSP_PWR_SetDacMux(true);
}

void DAC_SH_ExitStreamMode(void)
{
	BSP_FAST_CHG_Select(BSP_CHG_NONE);
	BSP_PWR_SetDacMux(false);
}

uint16_t DAC_SH_BuildMuxWord(uint8_t k, dacsh_region_t region, uint8_t pix_grp)
{
	return (uint16_t)((((uint16_t)(pix_grp & 0x1Fu)) << 4) | (((uint16_t)(region & 0x01u)) << 3) | ((uint16_t)(k & 0x07u)));
}

void DAC_SH_WriteMuxWord(uint16_t muxword)
{
	/* latch muxword by holding PIX_ADD_nSTB active during FMC write */
	BSP_FAST_WriteActive(BSP_SIG_PIX_ADD_nSTB, true);
	*fmc16(0x00u) = (uint16_t)(muxword & 0x01FFu);

	__DSB();

	BSP_FAST_WriteActive(BSP_SIG_PIX_ADD_nSTB, false);
}

void DAC_SH_WriteDac(dacsh_grp_t grp, uint16_t code_u12)
{
	if ((uint32_t)grp >= (uint32_t)DACSH_GRP_COUNT)
	{
		return;
	}

	*fmc16(s_grp_to_a0a2[(uint32_t)grp]) = (uint16_t)(code_u12 & 0x0FFFu);

	__DSB();
}

void DAC_SH_LdacPulseAll_cycles(uint32_t active_cycles)
{
	BSP_FAST_DAC_LDAC_PulseAll_cycles(active_cycles);
}

void DAC_SH_DacClrAssert(bool asserted)
{
	BSP_FAST_DAC_CLR_Assert(asserted);
}

void DAC_SH_CHG_Select(dacsh_chg_t sel)
{
	switch (sel)
	{
    	case DACSH_CHG_L:
    		BSP_FAST_CHG_Select(BSP_CHG_L);
    		break;

    	case DACSH_CHG_H:
    		BSP_FAST_CHG_Select(BSP_CHG_H);
    		break;

    	default:
    		BSP_FAST_CHG_Select(BSP_CHG_NONE);
    		break;
  }
}

void DAC_SH_SetPolarityPos(bool pos)
{
	BSP_ElePol_SetRaw(pos ? true : false);
}

