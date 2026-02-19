/**
 * @file    app.h
 * @brief   app module public interface.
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

#ifndef USR_APP_INC_APP_H_
#define USR_APP_INC_APP_H_

#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* called from main() */
void APP_Init(void);
void APP_Loop(void);

/* called from HAL call-backs (ISR context) */
void APP_Isr_OnTim6(void);
void APP_Isr_OnTim7(void);
void APP_Isr_OnExti(void);

#ifdef __cplusplus
}

#endif

#endif /* USR_APP_INC_APP_H_ */
