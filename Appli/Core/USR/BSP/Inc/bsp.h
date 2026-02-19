/**
 * @file    bsp.h
 * @brief   Board support package interface.
 *
 * Layer:    USR
 * Module:   BSP
 *
 * Summary:
 *   - Declares the public types, constants, and APIs for the BSP module.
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

#ifndef USR_BSP_INC_BSP_H_
#define USR_BSP_INC_BSP_H_

#pragma once

#include <stdbool.h>
#include <stdint.h>

/* BSP is the ONLY layer allowed to include main.h (pin truth source). */
#include "main.h"
#include "board_cfg.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  BSP_DIR_INPUT = 0,
  BSP_DIR_OUTPUT
} bsp_dir_t;

typedef enum {
  BSP_ACTIVE_LOW  = 0,
  BSP_ACTIVE_HIGH = 1
} bsp_active_pol_t;

typedef enum {
  /* Power / enables */
  BSP_SIG_DAC_MUX_EN,
  BSP_SIG_AN3V_EN,
  BSP_SIG_AN12V_nEN,
  BSP_SIG_AP12V_nEN,

  /* USB data switch */
  BSP_SIG_USB_MUX,
  BSP_SIG_USB_nEN,

  /* LEDs / Key */
  BSP_SIG_RGB_R,
  BSP_SIG_RGB_G,
  BSP_SIG_RGB_B,
  BSP_SIG_SINGLE_LED,
  BSP_SIG_I_nKEY,

  /* Power-good / status inputs */
  BSP_SIG_VDD3V_PG,
  BSP_SIG_VSYS_ST,
  BSP_SIG_AN3V_PG,
  BSP_SIG_VBUS_PG1,
  BSP_SIG_VBUS_PG2,

  /* PD controls / inputs */
  BSP_SIG_PD_RST1,
  BSP_SIG_PD_RST2,
  BSP_SIG_PD_nINT1,
  BSP_SIG_PD_nINT2,
  BSP_SIG_PD_nAttach1,
  BSP_SIG_PD_nAttach2,
  BSP_SIG_PD_GPIO1,
  BSP_SIG_PD_GPIO2,
  BSP_SIG_PD_PDO21,
  BSP_SIG_PD_PDO22,
  BSP_SIG_PD_PDO31,
  BSP_SIG_PD_PDO32,

  /* Fast strobes / DAC controls */
  BSP_SIG_PIX_ADD_nSTB,
  BSP_SIG_CHG_STB_nL,
  BSP_SIG_CHG_STB_nH,
  BSP_SIG_Ele_Polarity,
  BSP_SIG_DAC_nLDAC1,
  BSP_SIG_DAC_nLDAC2,
  BSP_SIG_DAC_nLDAC3,
  BSP_SIG_DAC_nCLR,

  BSP_SIG_COUNT
} bsp_sig_t;

typedef struct {
  const char*       name;
  GPIO_TypeDef*     port;
  uint16_t          pin;
  bsp_dir_t         dir;
  bsp_active_pol_t  active_pol;   /* for *_WriteActive / *_ReadActive (semantic) */
  uint8_t           default_raw;  /* raw default: 0=RESET, 1=SET (safe state) */
} bsp_pin_desc_t;

/* Pin table access (used by bsp_fast too) */
const bsp_pin_desc_t* BSP_Pin(bsp_sig_t id);

/* Apply known-safe defaults immediately after MX_GPIO_Init() */
void BSP_InitSafeState(void);

/* Raw level I/O */
void BSP_WriteRaw(bsp_sig_t id, bool level);
bool BSP_ReadRaw(bsp_sig_t id);

/* Active semantics I/O */
void BSP_WriteActive(bsp_sig_t id, bool active);
bool BSP_ReadActive(bsp_sig_t id);

/* ---------- Domain helpers (upper layer should use these) ---------- */
typedef enum { BSP_PD_PORT1 = 1, BSP_PD_PORT2 = 2 } bsp_pd_port_t;
typedef enum { BSP_USB_PATH_A = 0, BSP_USB_PATH_B = 1 } bsp_usb_path_t;

void BSP_DelayMs(uint32_t ms);

void BSP_PWR_SetAn3v(bool on);
void BSP_PWR_SetAn12v(bool on);
void BSP_PWR_SetAp12v(bool on);
void BSP_PWR_SetDacMux(bool on);

bool BSP_PWR_Vdd3v3Good(void);
bool BSP_PWR_VsysGood(void);
bool BSP_PWR_An3vGood(void);
bool BSP_PWR_VbusGood(uint8_t port1or2);

void BSP_USB_Select(bsp_usb_path_t path);
bsp_usb_path_t BSP_USB_GetSelected(void);
void BSP_USB_Enable(bool en); /* semantic enable */

void BSP_LED_Single(bool on);
void BSP_LED_RGB(bool r, bool g, bool b);
bool BSP_KEY_IsPressed(void);

void BSP_PD_Reset(bsp_pd_port_t p, bool asserted);
bool BSP_PD_HasAlert(bsp_pd_port_t p);
bool BSP_PD_IsAttached(bsp_pd_port_t p);
bool BSP_PD_ReadGPIO(bsp_pd_port_t p);
bool BSP_PD_ReadPDO2(bsp_pd_port_t p);
bool BSP_PD_ReadPDO3(bsp_pd_port_t p);

void BSP_ElePol_SetRaw(bool pol);

#ifdef __cplusplus
}
#endif


#endif  /* USR_BSP_INC_BSP_H_ */
