/**
 * @file    svc_key.h
 * @brief   svc_key module public interface.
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

#ifndef USR_APP_INC_SVC_KEY_H_
#define USR_APP_INC_SVC_KEY_H_

#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  KEY_EVT_NONE = 0,
  KEY_EVT_DOWN,
  KEY_EVT_UP,
  KEY_EVT_SHORT,
  KEY_EVT_LONG,
} key_evt_t;

/* call every 100us */
key_evt_t Key_Tick100us(uint32_t dt100us);

#ifdef __cplusplus
}

#endif

#endif  /* USR_APP_INC_SVC_KEY_H_ */
