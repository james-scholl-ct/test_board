/**
 * @file    app_evt.h
 * @brief   app_evt module public interface.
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

#ifndef USR_APP_INC_APP_EVT_H_
#define USR_APP_INC_APP_EVT_H_

#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif


typedef enum {
  APP_EVT_NONE = 0,

  /* from ISR/callback */
  APP_EVT_EXTI,

  /* from key service */
  APP_EVT_KEY_DOWN,
  APP_EVT_KEY_UP,
  APP_EVT_KEY_SHORT,
  APP_EVT_KEY_LONG,

  /* internal/system */
  APP_EVT_USB_CONFIGURED,   /* arg=0/1 */
} app_evt_id_t;

typedef struct {
  app_evt_id_t id;
  uint8_t      arg;
  uint16_t     u16;
} app_evt_t;

void     APP_Evtq_Init(void);
bool     APP_Evtq_PushFromIsr(app_evt_t e);
bool     APP_Evtq_Push(app_evt_t e);
bool     APP_Evtq_Pop(app_evt_t *e);
uint32_t APP_Evtq_DropCount(void);

#ifdef __cplusplus
}

#endif

#endif /* USR_APP_INC_APP_EVT_H_ */
