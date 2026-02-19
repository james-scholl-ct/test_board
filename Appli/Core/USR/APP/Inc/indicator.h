/**
 * @file    indicator.h
 * @brief   indicator module public interface.
 *
 * Layer:    USR
 * Module:   APP
 *
 * Summary:
 *   - Declares the public types, constants, and APIs for the APP module.
 *   - Keeps hardware access and project-global configuration out of public headers unless explicitly required.
 *
 * Notes:
 *   - Keep this file focused on a single responsibility; prefer splitting if the module grows.
 *   - Avoid including heavy device headers in public headers unless it is the pin-config truth source.
 *
 * Project: DAC_SH_V1.2.8 Firmware (Pixel writer + USB control)
 *
 * Copyright:
 *   Carillon Technologies, 2026
 */

#ifndef USR_APP_INC_INDICATOR_H_
#define USR_APP_INC_INDICATOR_H_

#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "sys_fsm.h"
#include "svc_pd.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  sys_state_t  sys;
  sys_warn_t   warn;
  uint16_t     fault_code;

  bool         digital_ok;
  bool         analog_ok;
  bool         usb_cfg;
  pd_level_t   pd_level;
} indicator_status_t;

void IND_Init(void);
void IND_Apply(const indicator_status_t *s);
void IND_Tick100us(uint32_t dt100us);

#ifdef __cplusplus
}

#endif

#endif /* USR_APP_INC_INDICATOR_H_ */
