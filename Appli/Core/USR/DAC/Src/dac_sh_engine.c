/**
 * @file    dac_sh_engine.c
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

#include "dac_sh_engine.h"
#include "dac_sh.h"
#include "pixel_voltage.h"
#include "pixel_table.h"
#include "cmsis_gcc.h"

#if defined(__GNUC__)
  #define DACSH_RAMFUNC  __attribute__((section(".RamFunc"), noinline))
#else
  #define DACSH_RAMFUNC
#endif

static uint32_t 	s_cyc_per_us 	= 0;
static uint32_t 	s_slot_cyc   	= 0; 						/* 1.5us */
static uint32_t 	s_win_cyc    	= 0; 						/* 12us */
static uint32_t 	s_ldac_low_cyc 	= 0;


typedef enum {
	DACSH_ST_IDLE = 0,
	DACSH_ST_PRIME_L0,
	DACSH_ST_LWIN_PROG_H,
	DACSH_ST_HWIN_PROG_L,
} dacsh_step_state_t;



static volatile bool s_enabled = false;
static bool s_stream_inited = false;
static dacsh_step_state_t s_st = DACSH_ST_IDLE;

static uint8_t 		s_pol = 0; 									/* 0:+ (Polar_CTL=1), 1:- (Polar_CTL=0) */
static uint8_t 		s_g   = 0; 									/* group 0..31 */

static inline void set_pix_group_safe(uint8_t pix_grp)
{
	uint16_t muxw = DAC_SH_BuildMuxWord(0, DACSH_L, pix_grp);

	DAC_SH_WriteMuxWord(muxw);
}

/* Kernel ： each k 1.5us process begin from DG4051 address latch t0 */
static DACSH_RAMFUNC void program_region_sh(dacsh_region_t region, uint8_t pix_grp_locked, uint8_t data_grp)
{
	const uint8_t rh = (uint8_t)(region == DACSH_H);

	/* load k=0 6CHs DAC register */
	DAC_SH_WriteDac(DACSH_GRP_DAC1A, g_prog_u12[rh][data_grp][0][0]);
	DAC_SH_WriteDac(DACSH_GRP_DAC2A, g_prog_u12[rh][data_grp][0][1]);
	DAC_SH_WriteDac(DACSH_GRP_DAC3A, g_prog_u12[rh][data_grp][0][2]);
	DAC_SH_WriteDac(DACSH_GRP_DAC1B, g_prog_u12[rh][data_grp][0][3]);
	DAC_SH_WriteDac(DACSH_GRP_DAC2B, g_prog_u12[rh][data_grp][0][4]);
	DAC_SH_WriteDac(DACSH_GRP_DAC3B, g_prog_u12[rh][data_grp][0][5]);

	/* disable interrupt request during the k process */
	uint32_t primask = __get_PRIMASK();
	__disable_irq();

	for (uint8_t k = 0; k < 8u; k++)
	{
		/* (1) begin of k process */
		uint16_t muxw = DAC_SH_BuildMuxWord(k, region, pix_grp_locked);
		DAC_SH_WriteMuxWord(muxw);
		uint32_t t0 = DAC_SH_NowCycles(); /* t0 = the moment of DG4051 address setting */

		/* (2) send nLDAC pulse for all 6-CHs */
		DAC_SH_LdacPulseAll_cycles(s_ldac_low_cyc);

		/* (3) pre-load 6CHs DAC register for next k process */
		if ((uint8_t)(k + 1u) < 8u)
		{
			uint8_t kn = (uint8_t)(k + 1u);
			DAC_SH_WriteDac(DACSH_GRP_DAC1A, g_prog_u12[rh][data_grp][kn][0]);
			DAC_SH_WriteDac(DACSH_GRP_DAC2A, g_prog_u12[rh][data_grp][kn][1]);
			DAC_SH_WriteDac(DACSH_GRP_DAC3A, g_prog_u12[rh][data_grp][kn][2]);
			DAC_SH_WriteDac(DACSH_GRP_DAC1B, g_prog_u12[rh][data_grp][kn][3]);
			DAC_SH_WriteDac(DACSH_GRP_DAC2B, g_prog_u12[rh][data_grp][kn][4]);
			DAC_SH_WriteDac(DACSH_GRP_DAC3B, g_prog_u12[rh][data_grp][kn][5]);
		}

		/* (4) delay k process until k slot >= 1.5us */
		DAC_SH_DelayUntil(t0 + s_slot_cyc);
  }

  if (!primask)
  {
	  	  __enable_irq();
  }
}

static inline void dacsh_stream_restart(void)
{
	if (!s_stream_inited)
	{
		DAC_SH_EnterStreamMode();
		DAC_SH_DacClrAssert(false);
		s_stream_inited = true;
	}

	DAC_SH_CHG_Select(DACSH_CHG_NONE);

	s_pol = 0u;
	DAC_SH_SetPolarityPos(true);

	s_g  = 0u;
	s_st = DACSH_ST_PRIME_L0;

}

void DAC_SH_Engine_Init(void)
{
	DAC_SH_Init();

	s_cyc_per_us = DAC_SH_CyclesPerUs();
	s_slot_cyc   = (s_cyc_per_us * 3u) / 2u;
	s_win_cyc    = s_slot_cyc * 8u;

	/* Set nLDAC pulse about 0.1us */
	s_ldac_low_cyc = (s_cyc_per_us + 9u) / 10u;

	if (s_ldac_low_cyc < 8u)
	{
		s_ldac_low_cyc = 8u;
	}
}

void DAC_SH_Engine_SetEnable(bool en)
{
	if (en)
	{
		if (!s_enabled)
		{
			s_enabled = true;
			dacsh_stream_restart();
		}
	}
	else
	{
		s_enabled = false;
		DAC_SH_CHG_Select(DACSH_CHG_NONE);

		if (s_stream_inited)
		{
			DAC_SH_ExitStreamMode();
			s_stream_inited = false;
		}

		s_st = DACSH_ST_IDLE;
	}
}

bool DAC_SH_Engine_IsEnabled(void)
{
	return s_enabled;
}


void DAC_SH_Engine_Task(void)
{
	if (!s_enabled)
	{
		return;
	}

	if ((!s_stream_inited) || (s_st == DACSH_ST_IDLE))
	{
		dacsh_stream_restart();
	}

	switch (s_st)
	{
    	case DACSH_ST_PRIME_L0:
    	{
    		DAC_SH_CHG_Select(DACSH_CHG_NONE);
    		set_pix_group_safe(0u);
    		program_region_sh(DACSH_L, 0u, 0u);
    		DAC_SH_CHG_Select(DACSH_CHG_L);

    		s_g = 0u;
    		s_st = DACSH_ST_LWIN_PROG_H;
    	} break;

    	case DACSH_ST_LWIN_PROG_H:
    	{
    		uint32_t t_win0 = DAC_SH_NowCycles();
    		program_region_sh(DACSH_H, s_g, s_g);
    		DAC_SH_DelayUntil(t_win0 + s_win_cyc);

    		DAC_SH_CHG_Select(DACSH_CHG_H);
    		s_st = DACSH_ST_HWIN_PROG_L;
    	} break;

    	case DACSH_ST_HWIN_PROG_L:
    	{
    		uint32_t t_win0 = DAC_SH_NowCycles();

    		if ((uint8_t)(s_g + 1u) < (uint8_t)PIX_GRP_COUNT)
    		{
    			program_region_sh(DACSH_L, s_g, (uint8_t)(s_g + 1u));
    		}

    		DAC_SH_DelayUntil(t_win0 + s_win_cyc);

    		DAC_SH_CHG_Select(DACSH_CHG_NONE);

    		if ((uint8_t)(s_g + 1u) < (uint8_t)PIX_GRP_COUNT)
    		{
    			s_g = (uint8_t)(s_g + 1u);
    			set_pix_group_safe(s_g);
    			DAC_SH_CHG_Select(DACSH_CHG_L);
    			s_st = DACSH_ST_LWIN_PROG_H;
    		}
    		else
    		{
    			/* ---- frame boundary / polarity boundary: safe-point ---- */
    			(void)PixelTable_TryCommitSafePoint();

    			if (s_pol == 0u)
    			{
    				s_pol = 1u;
    				DAC_SH_SetPolarityPos(false);
    			}
    			else
    			{
    				s_pol = 0u;
    				DAC_SH_SetPolarityPos(true);
    			}

    			s_st = DACSH_ST_PRIME_L0;
    		}
    	} break;

    	default:
    		s_st = DACSH_ST_PRIME_L0;
    		break;
	}
}


