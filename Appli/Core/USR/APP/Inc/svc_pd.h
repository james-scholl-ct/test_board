/**
 * @file    svc_pd.h
 * @brief   svc_pd module public interface.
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
#ifndef USR_APP_INC_SVC_PD_H_
#define USR_APP_INC_SVC_PD_H_

#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "bsp.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  PD_LVL_NONE = 0,
  PD_LVL_5V,
  PD_LVL_PDO2,
  PD_LVL_PDO3,
  PD_LVL_UNKNOWN,
} pd_level_t;

typedef struct {
  bool attached;
  bool vbus_pg;
  bool alert;
  bool pdo2_pin;
  bool pdo3_pin;

  pd_level_t level;

  bool explicit_pd;     /* from RDO object position */
  uint8_t rdo_obj_pos;  /* 0..7 */
  uint16_t op_ma;       /* 0.. */
} pd_status_t;

void        PD_UpdateAll(bool read_rdo);   /* 10ms period call-back */
pd_status_t PD_Get(bsp_pd_port_t p);

#ifdef __cplusplus
}

#endif

#endif /* USR_APP_INC_SVC_PD_H_ */
