/**
 * @file    bsp_stusb4500.h
 * @brief   Board support package interface.
 *
 * Layer:    USR
 * Module:   BSP
 *
 * Summary:
 *   - Declares the public types, constants, and APIs for the USB module.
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

#ifndef USR_BSP_INC_BSP_STUSB4500_H_
#define USR_BSP_INC_BSP_STUSB4500_H_

#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "bsp.h"          // Use bsp_pd_port_t and BSP_PD_* functions

#ifdef __cplusplus
extern "C" {
#endif

/* ---- Address mapping of STUSB4500 driver ----
 * 7-bit base = 0x28
 * addr7 = 0x28 | (ADDR1<<1) | ADDR0
 */
#define BSP_STUSB4500_ADDR_BASE_7BIT         (0x28u)
#define BSP_STUSB4500_ADDR7(ADDR1, ADDR0)    ((uint8_t)(BSP_STUSB4500_ADDR_BASE_7BIT | (((ADDR1)&1u) << 1) | ((ADDR0)&1u)))

/* Address straps:
 * STUSB4500_1: ADDR1/ADDR0 = 1/1 -> 0x2B
 * STUSB4500_2: ADDR1/ADDR0 = 0/0 -> 0x28
 */
#define BSP_STUSB4500_PORT1_ADDR7            (BSP_STUSB4500_ADDR7(1u, 1u))  /* 0x2B */
#define BSP_STUSB4500_PORT2_ADDR7            (BSP_STUSB4500_ADDR7(0u, 0u))  /* 0x28 */

#ifndef BSP_STUSB4500_I2C_TIMEOUT_MS
#define BSP_STUSB4500_I2C_TIMEOUT_MS         (5u)
#endif

typedef enum {
	BSP_STUSB_PORT1 = BSP_PD_PORT1,
	BSP_STUSB_PORT2 = BSP_PD_PORT2,
} 	bsp_stusb_port_t;

/* Thin I2C access (state-less) */
HAL_StatusTypeDef BSP_STUSB4500_ReadReg (bsp_stusb_port_t p, uint8_t reg, uint8_t *val);
HAL_StatusTypeDef BSP_STUSB4500_WriteReg(bsp_stusb_port_t p, uint8_t reg, uint8_t val);

HAL_StatusTypeDef BSP_STUSB4500_Read (bsp_stusb_port_t p, uint8_t reg, uint8_t *buf, uint16_t len);
HAL_StatusTypeDef BSP_STUSB4500_Write(bsp_stusb_port_t p, uint8_t reg, const uint8_t *buf, uint16_t len);

// --------------------
// NVM programming (FTP) helpers
// --------------------
// STUSB4500 NVM consists of 5 sectors x 8 bytes (total 40 bytes). Programming requires
// an explicit "hard reset" afterwards to take effect.
// NOTE: These functions perform raw FTP operations only; the caller must supply the
// sector payload matching the STUSB4500 NVM format.
//
// Returns HAL_OK on success; HAL_TIMEOUT on REQ timeout; HAL_ERROR on I2C failure.
HAL_StatusTypeDef BSP_STUSB4500_NvmReadAll(bsp_stusb_port_t p, uint8_t out_40bytes[40]);
HAL_StatusTypeDef BSP_STUSB4500_NvmWriteAll(bsp_stusb_port_t p, const uint8_t in_40bytes[40]);

/* Port helpers (use already-validated GPIO polarity via BSP) */
static inline void BSP_STUSB4500_ResetHard(bsp_stusb_port_t p, bool asserted)
{
	BSP_PD_Reset((bsp_pd_port_t)p, asserted);
}

static inline bool BSP_STUSB4500_IsAttached(bsp_stusb_port_t p)
{
	return BSP_PD_IsAttached((bsp_pd_port_t)p);
}

static inline bool BSP_STUSB4500_HasAlert(bsp_stusb_port_t p)
{
	return BSP_PD_HasAlert((bsp_pd_port_t)p);
}

#ifdef __cplusplus
}
#endif

#endif /* USR_BSP_INC_BSP_STUSB4500_H_ */
