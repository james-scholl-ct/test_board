/**
 * @file    svc_power.h
 * @brief   svc_power module public interface.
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
 *   - Avoid including heavy device headers in public headers unless it is the pin/config truth source.
 *
 * Project: DAC_SH_V1.2.8 Firmware (Pixel writer + USB control)
 *
 * Copyright:
 *   Carillon Technologies, 2026
 */
#ifndef USR_APP_INC_SVC_POWER_H_
#define USR_APP_INC_SVC_POWER_H_

#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  bool vdd3v3_ok;
  bool vsys_ok;
  bool an3v_ok;
  bool an12_ok;
  bool ap12_ok;
} pwr_status_t;

void Power_OffAll(void);
void Power_AnalogApply(bool on);
pwr_status_t Power_ReadStatus(void);

#ifdef __cplusplus
}

#endif

#endif  /* USR_APP_INC_SVC_POWER_H_ */
