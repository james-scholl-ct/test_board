/**
 * @file    sys_fsm.c
 * @brief   sys_fsm module implementation.
 *
 * Layer:    USR
 * Module:   FSM
 *
 * Summary:
 *   - Implements the FSM module behavior declared in the corresponding header(s).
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

#include "sys_fsm.h"
#include "svc_power.h"
#include "svc_pd.h"
#include "svc_pd_cfg.h"
#include "svc_usb_data.h"
#include "bsp.h"
#include "pixel_table.h"
#include "dac_sh_engine.h"


static void enter(sys_fsm_t *f, sys_state_t ns)
{
	f->st = ns;
	f->t_in_ms = 0;
	f->analog_step = 0;

	switch (ns)
	{
    	case SYS_RESET:
    		f->warn = SYS_WARN_NONE;
    		f->fault = F_NONE;
    		f->active_pd = BSP_PD_PORT1;
    		f->usb_path = BSP_USB_PATH_A;
    		Power_OffAll();
    		UsbData_Apply(BSP_USB_PATH_A, false);
    		BSP_PD_Reset(BSP_PD_PORT1, true);
    		BSP_PD_Reset(BSP_PD_PORT2, true);
    		DAC_SH_Engine_SetEnable(false);
    		PixelTable_SetStreaming(false);
    		break;

    	case SYS_WAIT_3V3:
    		BSP_PD_Reset(BSP_PD_PORT1, false);
    		BSP_PD_Reset(BSP_PD_PORT2, false);
    		DAC_SH_Engine_SetEnable(false);
    		PixelTable_SetStreaming(false);
    		break;

    	case SYS_PD_NVM_CHECK:
    		break;

    	case SYS_PD_NVM_PROMPT:
    		break;

    	case SYS_PD_NVM_PROGRAM:
    		break;

    	case SYS_WAIT_ATTACH:
    		break;

    	case SYS_WAIT_VBUS:
    		break;

    	case SYS_DIGITAL_ONLY_READY:
    		DAC_SH_Engine_SetEnable(false);
    		PixelTable_SetStreaming(false);
    		break;

    	case SYS_ANALOG_CONFIRM:
    	    DAC_SH_Engine_SetEnable(false);
    	    PixelTable_SetStreaming(false);
    	    break;

    	case SYS_ANALOG_PWR_UP:
    		break;

    	case SYS_ANALOG_ON_READY:
    		DAC_SH_Engine_SetEnable(true);
    		PixelTable_SetStreaming(true);
    		break;

    	case SYS_ANALOG_PWR_DOWN:
    		DAC_SH_Engine_SetEnable(false);
    		PixelTable_SetStreaming(false);
    		break;

    	case SYS_DEGRADED_ANALOG_FAULT:
    		DAC_SH_Engine_SetEnable(false);
    		PixelTable_SetStreaming(false);
    		break;

    	case SYS_FAULT_LATCH:
    		DAC_SH_Engine_SetEnable(false);
    		PixelTable_SetStreaming(false);
    		break;

    	default:
    		break;
	}
}

static void fault(sys_fsm_t *f, sys_fault_t code)
{
	f->fault = code;

	enter(f, SYS_FAULT_LATCH);

	Power_OffAll();

	UsbData_Apply(BSP_USB_PATH_A, false);
}

void SYS_Fsm_Init(sys_fsm_t *f)
{
	if (!f)
	{
		return;
	}

	*f = (sys_fsm_t){0};

	enter(f, SYS_RESET);
}

static bool digital_ok(void)
{
	pwr_status_t pw = Power_ReadStatus();

	return (pw.vdd3v3_ok && pw.vsys_ok);
}

void SYS_Fsm_Tick1ms(sys_fsm_t *f)
{
	if (!f)
	{
		return;
	}

	f->t_in_ms++;

	/* global: event queue overflow -> fault */
	/* check app.c  */

	switch (f->st)
	{
    	case SYS_RESET:
    		if (f->t_in_ms >= 10)
    		{
    			enter(f, SYS_WAIT_3V3);
    		}
    		break;

    	case SYS_WAIT_3V3:
    		if (digital_ok())
    		{
    			enter(f, SYS_PD_NVM_CHECK);
    		}
    		else
    		{
    			if (f->t_in_ms >= 500)
    			{
    				fault(f, F_PWR_3V3_TIMEOUT);
    			}
    		}
    		break;

    	case SYS_PD_NVM_CHECK:
    	{
    		/* One-time: validate embedded NVM image and read-back compare. */
    		(void)PdCfg_NvmBootCheck();

    		/* Always apply desired runtime PDOs (non-NVM) early, then verify. */
    		(void)PdCfg_ApplyRuntimeAll();

    		bool m1=false,m2=false;
    		(void)PdCfg_CheckAll(&m1,&m2);

    		if (m1 && m2)
    		{
    			enter(f, SYS_WAIT_ATTACH);
    		}
    		else
    		{
    			/* Only prompt NVM programming when an embedded image is valid AND read-back shows mismatch. */
    			if (PdCfg_NvmNeedProgram())
    			{
    				f->warn = SYS_WARN_PD_CFG_MISMATCH;
    				enter(f, SYS_PD_NVM_PROMPT);
    			}
    			else
    			{
    				/* Proceed without NVM wear; runtime PDO apply may still allow normal operation. */
    				f->warn = SYS_WARN_PD_CFG_MISMATCH;
    				enter(f, SYS_WAIT_ATTACH);
    			}
    		}
    	} break;

    	case SYS_PD_NVM_PROMPT:
    		/* wait key decision */
    		break;

    	case SYS_PD_NVM_PROGRAM:
    	{
    	    pd_status_t p1 = PD_Get(BSP_PD_PORT1);
    	    pd_status_t p2 = PD_Get(BSP_PD_PORT2);

    	    // Both PG signal of TPS259474ARPWR must be asset）
    	    if (!p1.vbus_pg || !p2.vbus_pg)
    	    {
    	        f->nvm_step = 0;
    	        break;
    	    }

    	    // Both STUSB4500 must be attached
    	    if (!p1.attached || !p2.attached)
    	    {
    	        f->nvm_step = 0;
    	        break;
    	    }

    	    // PD was set 5V default or 5V/3A
    	    const bool p1_ok = (!p1.explicit_pd) && (p1.level == PD_LVL_5V);
    	    const bool p2_ok = (!p2.explicit_pd) && (p2.level == PD_LVL_5V);
    	    if (!p1_ok || !p2_ok)
    	    {
    	        f->nvm_step = 0;
    	        break;
    	    }

            /* Gate: do not write NVM unless digital rails are OK and ALL analog rails are OFF. */
            const pwr_status_t pw = Power_ReadStatus();
            const bool digital_ok2 = (pw.vdd3v3_ok && pw.vsys_ok);
            const bool analog_off = (!pw.an3v_ok && !pw.an12_ok && !pw.ap12_ok);
            if (!digital_ok2 || !analog_off)
            {
                f->nvm_step = 0;
                break;
            }

            /* Extra safety: if read-back already matches, skip wear. */
            if (!PdCfg_NvmNeedProgram())
            {
                f->nvm_step = 0;
                enter(f, SYS_WAIT_ATTACH);
                break;
            }

            switch (f->nvm_step)
    	    {
    	    	case 0:
    	    		f->t_in_ms = 0;
    	    		f->nvm_step = 1;
    	    		break;

    	    	case 1:
    	    		if (f->t_in_ms < 100u) break;   // PG should be more stable
    	    		{
    	    			pd_cfg_rc_t rc = PdCfg_ProgramNvmAll();
    	    			if (rc == PD_CFG_DISABLED)
    	    			{
    	    				f->nvm_step = 0;
    	    				enter(f, SYS_WAIT_ATTACH);
    	    				break;
    	    			}

    	    			if (rc != PD_CFG_OK)
    	    			{
    	    				f->nvm_step = 0;
    	    				fault(f, F_PD_CFG_APPLY_FAIL);
    	    				break;
    	    			}
    	    		}

    	    		BSP_PD_Reset(BSP_PD_PORT1, true);
    	    		BSP_PD_Reset(BSP_PD_PORT2, true);
    	    		f->t_in_ms = 0;
    	    		f->nvm_step = 2;
    	    		break;

    	    	case 2:
    	    		if (f->t_in_ms < 10u) break;
    	    		BSP_PD_Reset(BSP_PD_PORT1, false);
    	    		BSP_PD_Reset(BSP_PD_PORT2, false);
    	    		f->t_in_ms = 0;
    	    		f->nvm_step = 3;
    	    		break;

    	    	case 3:
    	    		if (f->t_in_ms < 50u) break;
    	    		f->nvm_step = 0;
    	    		enter(f, SYS_WAIT_ATTACH);
    	    		break;

    	    	default:
    	    	    f->t_in_ms = 0;
    	    	    f->nvm_step = 1;
    	    	    break;
    	    }

    	} break;


    	case SYS_WAIT_ATTACH:
    	{
    		pd_status_t p1 = PD_Get(BSP_PD_PORT1);
    		pd_status_t p2 = PD_Get(BSP_PD_PORT2);

    		if (p1.attached || p2.attached)
    		{
    			/* pick port: 1 priority */
    			f->active_pd = p1.attached ? BSP_PD_PORT1 : BSP_PD_PORT2;
    			enter(f, SYS_WAIT_VBUS);
    		}
    	} break;

    	case SYS_WAIT_VBUS:
    	{
    		pd_status_t ap = PD_Get(f->active_pd);

    		if (!ap.attached)
    		{
    			enter(f, SYS_WAIT_ATTACH);
    			break;
    		}

    		if (ap.vbus_pg)
    		{
    			/* digital-only ready: connect USB path according to active pd */
    			f->usb_path = (f->active_pd == BSP_PD_PORT2) ? BSP_USB_PATH_B : BSP_USB_PATH_A;

    			UsbData_Apply(f->usb_path, true);
    			enter(f, SYS_DIGITAL_ONLY_READY);
    		}
    		else
    		{
    			if (f->t_in_ms >= 3000)
    			{
    				fault(f, F_PD_VBUS_TIMEOUT);
    			}
    		}
    	} break;

    	case SYS_DIGITAL_ONLY_READY:
    	{
    		if (!digital_ok())
    		{
    			fault(f, F_PWR_3V3_TIMEOUT);
    			break;
    		}
    		pd_status_t ap = PD_Get(f->active_pd);

    		if (!ap.attached || !ap.vbus_pg)
    		{
    			Power_OffAll();
    			UsbData_Apply(f->usb_path, false);
    			enter(f, SYS_WAIT_ATTACH);
    		}
    	} break;

        case SYS_ANALOG_CONFIRM:
        {
            if (!digital_ok())
            {
                fault(f, F_PWR_3V3_TIMEOUT);
                break;
            }

            pd_status_t ap = PD_Get(f->active_pd);
            if (!ap.attached || !ap.vbus_pg)
            {
                Power_OffAll();
                UsbData_Apply(f->usb_path, false);
                enter(f, SYS_WAIT_ATTACH);
                break;
            }

            /* Safety timeout: if user doesn't confirm in time, return to digital-only. */
            if (f->t_in_ms >= 5000u)
            {
                enter(f, SYS_DIGITAL_ONLY_READY);
            }
        } break;

        case SYS_ANALOG_PWR_UP:
        {
            /* step0: enable AN3V */
            if (f->analog_step == 0)
            {
                Power_AnalogApply(true); /* opens AN3V */
                f->analog_step = 1;
            }

            pwr_status_t pw = Power_ReadStatus();
            if (pw.an3v_ok)
            {
                BSP_PWR_SetAn12v(true);
                BSP_PWR_SetAp12v(true);
                BSP_PWR_SetDacMux(true);
                enter(f, SYS_ANALOG_ON_READY);
            }
            else
            {
                if (f->t_in_ms >= 500)
                {
                    enter(f, SYS_DEGRADED_ANALOG_FAULT);
                    Power_OffAll();
                    f->fault = F_PWR_ANALOG_UP_FAIL;
                }
            }
        } break;

    	case SYS_ANALOG_ON_READY:
    	{
    		if (!digital_ok())
    		{
    			fault(f, F_PWR_3V3_TIMEOUT);
    			break;
    		}
    		pd_status_t ap = PD_Get(f->active_pd);

    		if (!ap.attached || !ap.vbus_pg)
    		{
    			Power_OffAll();
    			UsbData_Apply(f->usb_path, false);

    			enter(f, SYS_WAIT_ATTACH);
    			break;
    		}
    		/* if analog collapses (only AN3V PG available now) */
    		if (!BSP_PWR_An3vGood())
    		{
    			enter(f, SYS_DEGRADED_ANALOG_FAULT);
    			Power_OffAll();

    			f->fault = F_PWR_ANALOG_DROP;
    		}
    	} break;

    	case SYS_ANALOG_PWR_DOWN:
    		Power_OffAll();
    		if (f->t_in_ms >= 50)
    		{
    			enter(f, SYS_DIGITAL_ONLY_READY);
    		}
    		break;

    	case SYS_DEGRADED_ANALOG_FAULT:
    		/* keep digital/usb alive; analog forced off */
    		if (!digital_ok())
    		{
    			fault(f, F_PWR_3V3_TIMEOUT);
    		}
    		break;

    	case SYS_FAULT_LATCH:
    		break;

    	default:
    		/* wait key long -> reset */
    		break;
	}
}

void SYS_Fsm_Dispatch(sys_fsm_t *f, app_evt_t e)
{
	if (!f) return;

	switch (f->st)
	{
    	case SYS_PD_NVM_PROMPT:
    		if (e.id == APP_EVT_KEY_LONG)
    		{
    			enter(f, SYS_PD_NVM_PROGRAM);
    		}
    		else
    		{
    			if (e.id == APP_EVT_KEY_SHORT)
    			{
    				f->warn = SYS_WARN_PD_CFG_SKIPPED;
    				enter(f, SYS_WAIT_ATTACH);
    			}
    		}
    		break;

    	case SYS_DIGITAL_ONLY_READY:
    		if (e.id == APP_EVT_KEY_LONG)
    		{
			enter(f, SYS_ANALOG_CONFIRM);
    		}
    		break;

    	case SYS_ANALOG_CONFIRM:
    		if (e.id == APP_EVT_KEY_SHORT)
    		{
    			// Confirm accepted -> enable analog power
    			enter(f, SYS_ANALOG_PWR_UP);
    		}
    		else
    		{
    			if (e.id == APP_EVT_KEY_LONG)
        		{
        			// Cancel
        			enter(f, SYS_DIGITAL_ONLY_READY);
        		}
    		}
    		break;

    	case SYS_ANALOG_PWR_UP:
    		// Emergency exit during ramp-up
    		if ((e.id == APP_EVT_KEY_SHORT) || (e.id == APP_EVT_KEY_LONG))
    		{
    			enter(f, SYS_ANALOG_PWR_DOWN);
    		}
    		break;

    	case SYS_ANALOG_ON_READY:
    		if ((e.id == APP_EVT_KEY_SHORT) || (e.id == APP_EVT_KEY_LONG))
    		{
    			enter(f, SYS_ANALOG_PWR_DOWN);
    		}
    		break;

    	case SYS_DEGRADED_ANALOG_FAULT:
    		if (e.id == APP_EVT_KEY_LONG)
    		{
    			enter(f, SYS_ANALOG_PWR_UP); /* retry */
    		}
    		break;

    	case SYS_FAULT_LATCH:
    		if (e.id == APP_EVT_KEY_LONG)
    		{
    			enter(f, SYS_RESET);
    		}
    		break;

    	default:
    		break;
  }
}
