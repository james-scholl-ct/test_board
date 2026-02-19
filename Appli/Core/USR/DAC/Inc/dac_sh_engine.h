/**
 * @file    dac_sh_engine.h
 * @brief   DAC control interface.
 *
 * Layer:    USR
 * Module:   DAC
 *
 * Summary:
 *   - Declares the public types, constants, and APIs for the DAC module.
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

#ifndef USR_DAC_INC_DAC_SH_ENGINE_H_
#define USR_DAC_INC_DAC_SH_ENGINE_H_

#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

void DAC_SH_Engine_Init(void);
void DAC_SH_Engine_SetEnable(bool en);
bool DAC_SH_Engine_IsEnabled(void);

/* cooperative: each call performs one 12us window step */
void DAC_SH_Engine_Task(void);

#ifdef __cplusplus
}
#endif


#endif /* USR_DAC_INC_DAC_SH_ENGINE_H_ */
