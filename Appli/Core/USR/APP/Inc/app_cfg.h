/**
 * @file    app_cfg.h
 * @brief   app_cfg module public interface.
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

#ifndef USR_APP_INC_APP_CFG_H_
#define USR_APP_INC_APP_CFG_H_

#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---------- time base ---------- */
#define APP_TICK_US              (100u)    /* TIM6: 0.1ms */
#define APP_FSM_PERIOD_MS        (1u)      /* FSM tick period */
#define APP_PD_POLL_PERIOD_MS    (10u)     /* PD pins + RDO poll period */
#define APP_IND_PERIOD_US        (100u)    /* Indicator tick period */

/* ---------- event queue ---------- */
#define APP_EVTQ_LEN             (32u)

/* ---------- key timings (100us ticks) ---------- */
#define KEY_DEBOUNCE_TICKS       (30u)     /* 3ms */
#define KEY_LONGPRESS_TICKS      (20000u)  /* 2s */

/* ---------- desired PDOs (Fixed supply) ----------
 * Encode as USB-PD Fixed PDO:
 *  - Voltage in 50mV units at bits[19:10]
 *  - Current in 10mA units at bits[9:0]
 *  - Supply type fixed = 0 at bits[31:30]
 */
#define PD_PDO_FIXED_MV_MA(mv, ma) ( ((uint32_t)(((mv)/50u) & 0x3FFu) << 10) | ((uint32_t)(((ma)/10u) & 0x3FFu)) )

#define APP_DESIRED_PDO1   PD_PDO_FIXED_MV_MA(5000u, 3000u)  /* 5V/3A  */
#define APP_DESIRED_PDO2   PD_PDO_FIXED_MV_MA(9000u, 2000u)  /* 9V/2A  */
#define APP_DESIRED_PDO3   PD_PDO_FIXED_MV_MA(9000u, 3000u)  /* 9V/3A  */

/* Enable “runtime PDO register apply” when mismatch found and confirmed.
 * This is SAFE (writes PDO registers) but is NOT true NVM programming.
 * True NVM write is left disabled by default to avoid bricking.
 */
#define APP_PD_ALLOW_RUNTIME_APPLY   (1u)

#ifndef APP_PD_ALLOW_NVM_WRITE
#define APP_PD_ALLOW_NVM_WRITE       (0u)  		/* keep 0 at beginning, then implement + verify later	*/
#endif

#ifndef APP_PD_NVM_IMAGE_VALID
#define APP_PD_NVM_IMAGE_VALID          (1u)
#endif

/* Engineering metadata for the embedded STUSB4500 40-byte NVM image.
 * These fields are NOT written into STUSB4500. They are used only by firmware to
 * validate the embedded image (CRC) and to decide whether NVM programming is needed.
 */
#ifndef APP_PD_NVM_IMAGE_MAGIC
#define APP_PD_NVM_IMAGE_MAGIC          (0x314D564Eu) /* 'NVM1' */
#endif

#ifndef APP_PD_NVM_IMAGE_VERSION
#define APP_PD_NVM_IMAGE_VERSION        (0x0001u)
#endif

#ifndef APP_PD_NVM_BOARD_REV
#define APP_PD_NVM_BOARD_REV            (0x0128u)     /* v1.2.8 */
#endif

#ifndef APP_PD_NVM_PROFILE_ID
#define APP_PD_NVM_PROFILE_ID           (0x0001u)
#endif

#ifndef APP_PD_NVM_IMAGE_CRC16
#define APP_PD_NVM_IMAGE_CRC16          (0x9047u)     /* CRC16-CCITT (poly=0x1021, init=0xFFFF) over (40-byte image + version/board_rev/profile_id)*/
#endif


#ifdef __cplusplus
}

#endif

#endif /* USR_APP_INC_APP_CFG_H_ */
