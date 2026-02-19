/**
 * @file    svc_pd_cfg.h
 * @brief   svc_pd_cfg module public interface.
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

#ifndef USR_APP_INC_SVC_PD_CFG_H_
#define USR_APP_INC_SVC_PD_CFG_H_

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "bsp.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  PD_CFG_OK = 0,
  PD_CFG_MISMATCH,
  PD_CFG_ERR_I2C,
  PD_CFG_ERR_APPLY,
  PD_CFG_DISABLED,     // for NVM programming switch
} pd_cfg_rc_t;


pd_cfg_rc_t PdCfg_CheckAll(bool *p1_match, bool *p2_match);
pd_cfg_rc_t PdCfg_ApplyRuntimeAll(void); /* 写 PDO 寄存器（非NVM） */

// Program STUSB4500 NVM (persistent). This is optional and can be disabled at build time.
// WARNING: Writing NVM is a wear operation; do not call in a tight loop.
pd_cfg_rc_t PdCfg_ProgramNvmAll(void);

/* One-time boot check: validate embedded image (magic/version/crc) and compare against
 * STUSB4500 current NVM (read-back). Safe to call multiple times.
 */
pd_cfg_rc_t PdCfg_NvmBootCheck(void);

/* Runtime decision flags updated by PdCfg_NvmBootCheck(). */
bool PdCfg_NvmImageValid(void);
bool PdCfg_NvmNeedProgram(void);
bool PdCfg_NvmPortMatch(bsp_pd_port_t p);


#ifdef __cplusplus
}

#endif

#endif /* USR_APP_INC_SVC_PD_CFG_H_  */
