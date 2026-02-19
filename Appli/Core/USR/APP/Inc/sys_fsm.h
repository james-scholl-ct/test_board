/**
 * @file    sys_fsm.h
 * @brief   sys_fsm module public interface.
 *
 * Layer:    USR
 * Module:   FSM
 *
 * Summary:
 *   - Declares the public types, constants, and APIs for the FSM module.
 *   - Keeps hardware access and project-global configuration out of public headers unless explicitly required.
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
#ifndef USR_APP_INC_SYS_FSM_H_
#define USR_APP_INC_SYS_FSM_H_

#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "app_evt.h"
#include "bsp.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  SYS_RESET = 0,
  SYS_WAIT_3V3,

  SYS_PD_NVM_CHECK,
  SYS_PD_NVM_PROMPT,
  SYS_PD_NVM_PROGRAM,

  SYS_WAIT_ATTACH,
  SYS_WAIT_VBUS,

  SYS_DIGITAL_ONLY_READY,   /* Digital-only ready (safe) */
  SYS_ANALOG_CONFIRM,       /* Confirm before enabling analog power */
  SYS_ANALOG_PWR_UP,
  SYS_ANALOG_ON_READY,      /* press key for 0.5s to disable analog power rails */
  SYS_ANALOG_PWR_DOWN,

  SYS_DEGRADED_ANALOG_FAULT,/* Single_LED blink*/
  SYS_FAULT_LATCH,          /* Fault latch state, Press key for 2s to reset */
} sys_state_t;

typedef enum {
  SYS_WARN_NONE = 0,
  SYS_WARN_PD_CFG_MISMATCH,
  SYS_WARN_PD_CFG_SKIPPED,
  SYS_WARN_PD_CFG_UNKNOWN,
  SYS_WARN_USB_NOT_CONFIGURED,
} sys_warn_t;

typedef enum {
  F_NONE = 0x0000,
  F_PWR_3V3_TIMEOUT     = 0x1001,
  F_PD_VBUS_TIMEOUT     = 0x2001,
  F_PWR_ANALOG_UP_FAIL  = 0x1002,
  F_PWR_ANALOG_DROP     = 0x1003,
  F_PD_CFG_APPLY_FAIL   = 0x2002,
  F_SYS_EVTQ_OVERFLOW   = 0xF001,
} sys_fault_t;

typedef struct {
  sys_state_t    st;
  sys_warn_t     warn;
  sys_fault_t    fault;

  bsp_pd_port_t  active_pd;
  bsp_usb_path_t usb_path;

  uint32_t       t_in_ms;       /* time in current state */
  uint8_t        analog_step;   /* for power-up sequencing */
  uint8_t        nvm_step;      /* for SYS_PD_NVM_PROGRAM sequencing */
} sys_fsm_t;


void SYS_Fsm_Init(sys_fsm_t *f);
void SYS_Fsm_Tick1ms(sys_fsm_t *f);
void SYS_Fsm_Dispatch(sys_fsm_t *f, app_evt_t e);

#ifdef __cplusplus
}

#endif

#endif /* USR_APP_INC_SYS_FSM_H_ */
