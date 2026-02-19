/**
 * @file    bsp_stusb4500.c
 * @brief   Board support package implementation.
 *
 * Layer:    USR
 * Module:   BSP
 *
 * Summary:
 *   - Implements the USB module behavior declared in the corresponding header(s).
 *   - Assumes compile-time configuration is provided by the project build and included headers.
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

#include "bsp_stusb4500.h"

// -----------------------------------------------------------------------------
// STUSB4500 NVM access via FTP registers
// -----------------------------------------------------------------------------
// This implementation follows the generic I2C FTP procedure used by common
// STUSB4500 tools. It is intentionally low-level: the caller must provide a full
// 40-byte NVM image (5 sectors x 8 bytes) matching ST's NVM format.
//
// Key registers
#define STUSB_FTP_PASWD_REG      (0x95u)
#define STUSB_FTP_CTRL0          (0x96u)
#define STUSB_FTP_CTRL1          (0x97u)
#define STUSB_FTP_RW_BUFFER      (0x53u)   // 0x53..0x5A (8 bytes)

// CTRL0 bits
#define STUSB_FTP_CTRL0_PWR      (0x80u)
#define STUSB_FTP_CTRL0_RST_N    (0x40u)
#define STUSB_FTP_CTRL0_REQ      (0x10u)

// CTRL1 opcodes (lower 3 bits)
#define STUSB_FTP_OPCODE_READ        (0x00u)
#define STUSB_FTP_OPCODE_WRITE_PLR   (0x01u)
#define STUSB_FTP_OPCODE_WRITE_SER   (0x02u)
#define STUSB_FTP_OPCODE_ERASE_SECTOR (0x05u)
#define STUSB_FTP_OPCODE_PROG_SECTOR  (0x06u)
#define STUSB_FTP_OPCODE_SOFT_PROG_SECTOR (0x07u)

#ifndef BSP_STUSB4500_NVM_REQ_TIMEOUT_MS
#define BSP_STUSB4500_NVM_REQ_TIMEOUT_MS  (500u)
#endif

static HAL_StatusTypeDef ftp_wait_req_clear(bsp_stusb_port_t p)
{
	uint32_t t0 = HAL_GetTick();
	while ((HAL_GetTick() - t0) < BSP_STUSB4500_NVM_REQ_TIMEOUT_MS)
	{
		uint8_t v = 0;
		if (BSP_STUSB4500_ReadReg(p, STUSB_FTP_CTRL0, &v) != HAL_OK)
		{
			return HAL_ERROR;
		}
		if ((v & STUSB_FTP_CTRL0_REQ) == 0u)
		{
			return HAL_OK;
		}
	}
	return HAL_TIMEOUT;
}

static HAL_StatusTypeDef ftp_unlock(bsp_stusb_port_t p, bool unlock)
{
	return BSP_STUSB4500_WriteReg(p, STUSB_FTP_PASWD_REG, unlock ? 0x47u : 0x00u);
}

static HAL_StatusTypeDef ftp_exec(bsp_stusb_port_t p, uint8_t sector, uint8_t ctrl1_opcode)
{
	// ctrl1_opcode is expected pre-packed in CTRL1 (including any masks in upper bits)
	if (BSP_STUSB4500_WriteReg(p, STUSB_FTP_CTRL1, ctrl1_opcode) != HAL_OK)
	{
		return HAL_ERROR;
	}
	// Commit command: PWR | RST_N | REQ | sector
	uint8_t c0 = (uint8_t)(STUSB_FTP_CTRL0_PWR | STUSB_FTP_CTRL0_RST_N | STUSB_FTP_CTRL0_REQ | (sector & 0x07u));
	if (BSP_STUSB4500_WriteReg(p, STUSB_FTP_CTRL0, c0) != HAL_OK)
	{
		return HAL_ERROR;
	}
	return ftp_wait_req_clear(p);
}

HAL_StatusTypeDef BSP_STUSB4500_NvmReadAll(bsp_stusb_port_t p, uint8_t out_40bytes[40])
{
	if (out_40bytes == NULL)
	{
		return HAL_ERROR;
	}

	if (ftp_unlock(p, true) != HAL_OK)
	{
		return HAL_ERROR;
	}

	for (uint8_t sector = 0u; sector < 5u; sector++)
	{
		// READ opcode
		HAL_StatusTypeDef rc = ftp_exec(p, sector, STUSB_FTP_OPCODE_READ);
		if (rc != HAL_OK)
		{
			(void)ftp_unlock(p, false);
			return rc;
		}

		// After READ, 8 bytes are available in RW buffer 0x53..0x5A
		if (BSP_STUSB4500_Read(p, STUSB_FTP_RW_BUFFER, &out_40bytes[sector * 8u], 8u) != HAL_OK)
		{
			(void)ftp_unlock(p, false);
			return HAL_ERROR;
		}
	}

	(void)ftp_unlock(p, false);
	return HAL_OK;
}

HAL_StatusTypeDef BSP_STUSB4500_NvmWriteAll(bsp_stusb_port_t p, const uint8_t in_40bytes[40])
{
	if (in_40bytes == NULL)
	{
		return HAL_ERROR;
	}

	// Build a 1-hot sector mask from the provided buffer.
	// Here we assume caller wants to program all 5 sectors.
	const uint8_t sector_mask = 0x1Fu; // sectors 0..4

	if (ftp_unlock(p, true) != HAL_OK)
	{
		return HAL_ERROR;
	}

	// Erase (WRITE_SER -> SOFT_PROG_SECTOR -> ERASE_SECTOR)
	// WRITE_SER uses CTRL1 upper bits as sector mask << 3.
	HAL_StatusTypeDef rc = ftp_exec(p, 0u, (uint8_t)((sector_mask << 3) | STUSB_FTP_OPCODE_WRITE_SER));
	if (rc != HAL_OK) { (void)ftp_unlock(p, false); return rc; }
	
	rc = ftp_exec(p, 0u, STUSB_FTP_OPCODE_SOFT_PROG_SECTOR);
	if (rc != HAL_OK) { (void)ftp_unlock(p, false); return rc; }
	
	rc = ftp_exec(p, 0u, STUSB_FTP_OPCODE_ERASE_SECTOR);
	if (rc != HAL_OK) { (void)ftp_unlock(p, false); return rc; }

	// Program each sector
	for (uint8_t sector = 0u; sector < 5u; sector++)
	{
		// Load RW buffer
		if (BSP_STUSB4500_Write(p, STUSB_FTP_RW_BUFFER, &in_40bytes[sector * 8u], 8u) != HAL_OK)
		{
			(void)ftp_unlock(p, false);
			return HAL_ERROR;
		}

		// WRITE_PLR
		rc = ftp_exec(p, 0u, STUSB_FTP_OPCODE_WRITE_PLR);
		if (rc != HAL_OK) { (void)ftp_unlock(p, false); return rc; }
		// PROG_SECTOR uses sector index in CTRL0
		rc = ftp_exec(p, sector, STUSB_FTP_OPCODE_PROG_SECTOR);
		if (rc != HAL_OK) { (void)ftp_unlock(p, false); return rc; }
	}

	// Exit programming mode (CTRL0 <= RST_N; CTRL1 <= 0; PASSWD <= 0)
	(void)BSP_STUSB4500_WriteReg(p, STUSB_FTP_CTRL0, STUSB_FTP_CTRL0_RST_N);
	(void)BSP_STUSB4500_WriteReg(p, STUSB_FTP_CTRL1, 0u);
	(void)ftp_unlock(p, false);

	return HAL_OK;
}
#include "i2c.h"   // CubeMX

static inline uint16_t addr8(uint8_t addr7)
{
	return (uint16_t)(addr7 << 1);
}

static inline uint8_t addr7_by_port(bsp_stusb_port_t p)
{
	return (p == BSP_STUSB_PORT1) ? BSP_STUSB4500_PORT1_ADDR7 : BSP_STUSB4500_PORT2_ADDR7;
}

HAL_StatusTypeDef BSP_STUSB4500_ReadReg(bsp_stusb_port_t p, uint8_t reg, uint8_t *val)
{
	if (!val)
	{
		return HAL_ERROR;
	}

	const uint8_t a7 = addr7_by_port(p);

	return HAL_I2C_Mem_Read(&hi2c1, addr8(a7), reg, I2C_MEMADD_SIZE_8BIT, val, 1u, BSP_STUSB4500_I2C_TIMEOUT_MS);
}

HAL_StatusTypeDef BSP_STUSB4500_WriteReg(bsp_stusb_port_t p, uint8_t reg, uint8_t val)
{
	const uint8_t a7 = addr7_by_port(p);

	return HAL_I2C_Mem_Write(&hi2c1, addr8(a7), reg, I2C_MEMADD_SIZE_8BIT, &val, 1u, BSP_STUSB4500_I2C_TIMEOUT_MS);
}

HAL_StatusTypeDef BSP_STUSB4500_Read(bsp_stusb_port_t p, uint8_t reg, uint8_t *buf, uint16_t len)
{
	if (!buf || len == 0u)
	{
		return HAL_ERROR;
	}

	const uint8_t a7 = addr7_by_port(p);

	return HAL_I2C_Mem_Read(&hi2c1, addr8(a7), reg, I2C_MEMADD_SIZE_8BIT, buf, len, BSP_STUSB4500_I2C_TIMEOUT_MS);
}

HAL_StatusTypeDef BSP_STUSB4500_Write(bsp_stusb_port_t p, uint8_t reg, const uint8_t *buf, uint16_t len)
{
	if (!buf || len == 0u)
	{
		return HAL_ERROR;
	}

	const uint8_t a7 = addr7_by_port(p);

	return HAL_I2C_Mem_Write(&hi2c1, addr8(a7), reg, I2C_MEMADD_SIZE_8BIT, (uint8_t*)buf, len, BSP_STUSB4500_I2C_TIMEOUT_MS);
}
