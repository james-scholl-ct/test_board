/**
 * @file    board_cfg.h
 * @brief   board_cfg module public interface.
 *
 * Layer:    USR
 * Module:   BSP
 *
 * Summary:
 *   - Declares the public types, constants, and APIs for the Board module.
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

#ifndef USR_BSP_INC_BOARD_CFG_H_
#define USR_BSP_INC_BOARD_CFG_H_

#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Board identification */
#define BOARD_NAME            "DACSH_Driver"
#define BOARD_REV_HEX         (0x0128u)   /* V1.28 */

/* ---------------- Polarity conventions ----------------
 *  - EN pins:  active-high (HIGH = enable), default LOW  = OFF
 *  - nEN pins: active-low  (LOW  = enable), default HIGH = disable (safe)
 *  - n* pins:  active-low  (LOW  = asserted), default HIGH = de-assert
 *  - LEDs:     active-high (HIGH = on), default LOW  = off
 *  - PG/ST:    assume HIGH = good
 * ------------------------------------------------------ */

#define BSP_EN_ACTIVE_HIGH            (1u)  /* DAC_MUX_EN / AN3V_EN */
#define BSP_NEN_ACTIVE_LOW            (1u)  /* AN12V_nEN / AP12V_nEN / USB_nEN */

/* Backward-compatible alias (deprecated): */
#define BSP_USB_NEN_ACTIVE_LOW        BSP_NEN_ACTIVE_LOW
#define BSP_NSTB_ACTIVE_LOW           (1u)  /* PIX_ADD_nSTB / CHG_STB_nL / CHG_STB_nH */
#define BSP_DAC_NCTRL_ACTIVE_LOW      (1u)  /* DAC_nLDAC1/2/3 / DAC_nCLR */

#define BSP_LED_ACTIVE_HIGH           (1u)

/* Default RAW levels (0=RESET/LOW, 1=SET/HIGH). Keep single-source-of-truth here. */
#define BSP_EN_DEFAULT_RAW            (0u)  /* EN pins: LOW = OFF */
#define BSP_NEN_DEFAULT_RAW           (1u)  /* nEN pins: HIGH = disable (safe) */
#define BSP_N_DEFAULT_RAW             (1u)  /* n* pins: HIGH = de-assert */
#define BSP_LED_DEFAULT_RAW           (0u)  /* LEDs: LOW = off */

#define BSP_PG_GOOD_HIGH              (1u)  /* VDD3V_PG / VBUS_PG1/2 / VSYS_ST / AN3V_PG */
#define BSP_PD_RESET_ASSERT_HIGH      (1u)  /* PD_RST1/2: asserted when HIGH, default LOW = released */
#define BSP_PD_NINT_ACTIVE_LOW        (1u)
#define BSP_PD_NATTACH_ACTIVE_LOW     (1u)

/* Ele_Polarity default raw level from CubeMX: default LOW */
#define BSP_ELE_POL_DEFAULT_RAW       (0u)

#ifdef __cplusplus
}
#endif

#endif /* USR_BSP_INC_BOARD_CFG_H_ */
