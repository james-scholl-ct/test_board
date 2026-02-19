/**
 * @file    svc_pd_cfg.c
 * @brief   svc_pd_cfg module implementation.
 *
 * Layer:    USR
 * Module:   APP
 *
 * Summary:
 *   - Implements the APP module behavior declared in the corresponding header(s).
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

#include "svc_pd_cfg.h"
#include "app_cfg.h"
#include "bsp_stusb4500.h"
#include <string.h>

// Optional persistent NVM programming.
// Provide a full 40-byte NVM image (5 sectors x 8 bytes) for STUSB4500.
// The exact NVM format is documented in ST's programming notes / tools.
// By default we keep this disabled to reduce risk.

// Place holders: fill these 40 bytes from a known-good NVM dump (ST GUI or script)
// that matches your desired power profiles.
#if (APP_PD_NVM_IMAGE_VALID != 0)
static const uint8_t s_nvm_image_40bytes[40] = {
    // Sector0..4, 8 bytes each
    0x00,0x00,0x60,0x55,0x01,0x8Au,0x00,0x00,
    0x10,0x40,0x9Cu,0x1Cu,0xFFu,0x01,0x3Cu,0xDFu,
    0x02,0x40,0x0Fu,0x00,0x32,0x00,0xFCu,0xF1u,
    0x00,0x19,0x56,0xAFu,0xF5u,0x35,0x5Fu,0x00,
    0x00,0x4Bu,0x90,0x21,0x43,0x00,0x40,0xFBu,
};
typedef struct
{
    uint32_t magic;
    uint16_t version;
    uint16_t board_rev;
    uint16_t profile_id;
    uint16_t crc16;
} pd_nvm_desc_t;

static const pd_nvm_desc_t s_nvm_desc = {
    .magic      = (uint32_t)APP_PD_NVM_IMAGE_MAGIC,
    .version    = (uint16_t)APP_PD_NVM_IMAGE_VERSION,
    .board_rev  = (uint16_t)APP_PD_NVM_BOARD_REV,
    .profile_id = (uint16_t)APP_PD_NVM_PROFILE_ID,
    .crc16      = (uint16_t)APP_PD_NVM_IMAGE_CRC16,
};

static bool s_nvm_boot_checked = false;
static bool s_nvm_image_valid = false;
static bool s_nvm_match_p1 = false;
static bool s_nvm_match_p2 = false;
static bool s_nvm_need_program = false;

static uint16_t crc16_ccitt_0x1021(const uint8_t *data, uint32_t len)
{
    uint16_t crc = 0xFFFFu;

    for (uint32_t i = 0; i < len; i++)
    {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);

        for (uint8_t b = 0; b < 8u; b++)
        {
            if (crc & 0x8000u)
            {
                crc = (uint16_t)((uint16_t)(crc << 1) ^ 0x1021u);
            }
            else
            {
                crc = (uint16_t)(crc << 1);
            }
        }
    }

    return crc;
}

#endif


/* PDO1..3 Regs: 0x85-0x88, 0x89-0x8C, 0x8D-0x90 (LSB first) */
#define REG_PDO1  (0x85u)
#define REG_PDO2  (0x89u)
#define REG_PDO3  (0x8Du)

static bool read_u32(bsp_pd_port_t p, uint8_t reg, uint32_t *out)
{
	uint8_t b[4] = {0};

	if (BSP_STUSB4500_Read((bsp_stusb_port_t)p, reg, b, 4) != HAL_OK)
	{
		return false;
	}

	*out = ((uint32_t)b[0]) | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);

	return true;
}

static bool write_u32(bsp_pd_port_t p, uint8_t reg, uint32_t v)
{
	uint8_t b[4] = {
			(uint8_t)(v & 0xFFu),
			(uint8_t)((v>>8)&0xFFu),
			(uint8_t)((v>>16)&0xFFu),
			(uint8_t)((v>>24)&0xFFu)
	};

	return (BSP_STUSB4500_Write((bsp_stusb_port_t)p, reg, b, 4) == HAL_OK);
}

static bool check_one(bsp_pd_port_t p)
{
	uint32_t p1=0,p2=0,p3=0;

	if (!read_u32(p, REG_PDO1, &p1))
	{
		return false;
	}

	if (!read_u32(p, REG_PDO2, &p2))
	{
		return false;
	}

	if (!read_u32(p, REG_PDO3, &p3))
	{
		return false;
	}

	return (p1==APP_DESIRED_PDO1) && (p2==APP_DESIRED_PDO2) && (p3==APP_DESIRED_PDO3);
}

pd_cfg_rc_t PdCfg_CheckAll(bool *p1_match, bool *p2_match)
{
	if (p1_match)
	{
		*p1_match = false;
	}

	if (p2_match)
	{
		*p2_match = false;
	}

	bool m1 = check_one(BSP_PD_PORT1);
	bool m2 = check_one(BSP_PD_PORT2);

	if (p1_match)
	{
		*p1_match = m1;
	}

	if (p2_match)
	{
		*p2_match = m2;
	}

	/* if I2C false, return MISMATCH */
	return (m1 && m2) ? PD_CFG_OK : PD_CFG_MISMATCH;
}

pd_cfg_rc_t PdCfg_ApplyRuntimeAll(void)
{
#if (APP_PD_ALLOW_RUNTIME_APPLY==0)
	return PD_CFG_ERR_APPLY;
#else
	bool ok = true;
	ok &= write_u32(BSP_PD_PORT1, REG_PDO1, APP_DESIRED_PDO1);
	ok &= write_u32(BSP_PD_PORT1, REG_PDO2, APP_DESIRED_PDO2);
	ok &= write_u32(BSP_PD_PORT1, REG_PDO3, APP_DESIRED_PDO3);

	ok &= write_u32(BSP_PD_PORT2, REG_PDO1, APP_DESIRED_PDO1);
	ok &= write_u32(BSP_PD_PORT2, REG_PDO2, APP_DESIRED_PDO2);
	ok &= write_u32(BSP_PD_PORT2, REG_PDO3, APP_DESIRED_PDO3);

	return ok ? PD_CFG_OK : PD_CFG_ERR_APPLY;
#endif
}

pd_cfg_rc_t PdCfg_ProgramNvmAll(void)
{
#if (APP_PD_ALLOW_NVM_WRITE == 0)
    return PD_CFG_DISABLED;
#else
    (void)PdCfg_NvmBootCheck();

    if (!PdCfg_NvmImageValid())
    {
        return PD_CFG_DISABLED;
    }

    if (!PdCfg_NvmNeedProgram())
    {
        /* Already matches expected image; no wear action. */
        return PD_CFG_OK;
    }

    bool ok = true;

    ok &= (BSP_STUSB4500_NvmWriteAll(BSP_STUSB_PORT1, s_nvm_image_40bytes) == HAL_OK);
    ok &= (BSP_STUSB4500_NvmWriteAll(BSP_STUSB_PORT2, s_nvm_image_40bytes) == HAL_OK);

    /* Update cached decision (best-effort). */
    if (ok)
    {
        s_nvm_match_p1 = true;
        s_nvm_match_p2 = true;
        s_nvm_need_program = false;
    }

    return ok ? PD_CFG_OK : PD_CFG_ERR_APPLY;
#endif
}


pd_cfg_rc_t PdCfg_NvmBootCheck(void)
{
    if (s_nvm_boot_checked)
    {
        return PD_CFG_OK;
    }

    s_nvm_boot_checked = true;
    s_nvm_image_valid = false;
    s_nvm_need_program = false;
    s_nvm_match_p1 = false;
    s_nvm_match_p2 = false;

#if (APP_PD_NVM_IMAGE_VALID == 0)
    /* Image explicitly disabled by build config. */
    return PD_CFG_OK;
#else
    /* Validate embedded image by metadata + CRC. */
    uint8_t crc_buf[46u];
    memcpy(crc_buf, s_nvm_image_40bytes, 40u);
    crc_buf[40] = (uint8_t)(APP_PD_NVM_IMAGE_VERSION & 0xFFu);
    crc_buf[41] = (uint8_t)((APP_PD_NVM_IMAGE_VERSION >> 8) & 0xFFu);
    crc_buf[42] = (uint8_t)(APP_PD_NVM_BOARD_REV & 0xFFu);
    crc_buf[43] = (uint8_t)((APP_PD_NVM_BOARD_REV >> 8) & 0xFFu);
    crc_buf[44] = (uint8_t)(APP_PD_NVM_PROFILE_ID & 0xFFu);
    crc_buf[45] = (uint8_t)((APP_PD_NVM_PROFILE_ID >> 8) & 0xFFu);
    const uint16_t crc = crc16_ccitt_0x1021(crc_buf, 46u);

    if (	(s_nvm_desc.magic == (uint32_t)APP_PD_NVM_IMAGE_MAGIC) 			&&
    		(s_nvm_desc.version == (uint16_t)APP_PD_NVM_IMAGE_VERSION) 		&&
			(s_nvm_desc.board_rev == (uint16_t)APP_PD_NVM_BOARD_REV) 		&&
			(s_nvm_desc.profile_id == (uint16_t)APP_PD_NVM_PROFILE_ID) 		&&
			(s_nvm_desc.crc16 == crc) 	)
    {
        s_nvm_image_valid = true;
    }
    if (!s_nvm_image_valid)
    {
        return PD_CFG_OK;
    }

    uint8_t rd1[40] = {0};
    uint8_t rd2[40] = {0};

    if (BSP_STUSB4500_NvmReadAll(BSP_STUSB_PORT1, rd1) != HAL_OK)
    {
        s_nvm_boot_checked = false;
        return PD_CFG_ERR_I2C;
    }

    if (BSP_STUSB4500_NvmReadAll(BSP_STUSB_PORT2, rd2) != HAL_OK)
    {
        s_nvm_boot_checked = false;
        return PD_CFG_ERR_I2C;
    }


    s_nvm_match_p1 = (memcmp(rd1, s_nvm_image_40bytes, 40u) == 0);
    s_nvm_match_p2 = (memcmp(rd2, s_nvm_image_40bytes, 40u) == 0);
    s_nvm_need_program = (!s_nvm_match_p1) || (!s_nvm_match_p2);

    return PD_CFG_OK;
#endif
}

bool PdCfg_NvmImageValid(void)
{
    (void)PdCfg_NvmBootCheck();
    return s_nvm_image_valid;
}

bool PdCfg_NvmNeedProgram(void)
{
    (void)PdCfg_NvmBootCheck();
    return (s_nvm_image_valid && s_nvm_need_program);
}

bool PdCfg_NvmPortMatch(bsp_pd_port_t p)
{
    (void)PdCfg_NvmBootCheck();

    if (p == BSP_PD_PORT1)
    {
        return s_nvm_match_p1;
    }
    else if (p == BSP_PD_PORT2)
    {
        return s_nvm_match_p2;
    }
    else
    {
        return false;
    }
}

