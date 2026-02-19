/**
 * @file    svc_pd.c
 * @brief   svc_pd module implementation.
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

#include "svc_pd.h"
#include "bsp_stusb4500.h"

#define STUSB_REG_RDO0  (0x91u)

static pd_status_t s_pd1, s_pd2;

// VBUS_PG de-bounce (updated at PD_UpdateAll() cadence; currently 10ms from FSM)
// 5 samples => ~50ms stable time for both rising and falling edges.
#define PD_VBUSPG_DB_COUNT_MAX   (5u)
#define PD_VBUSPG_PORT_COUNT     (2u)
static uint8_t s_vbuspg_cnt[PD_VBUSPG_PORT_COUNT] = {0};
static bool    s_vbuspg_db [PD_VBUSPG_PORT_COUNT] = {false};

static uint8_t port_to_idx(bsp_pd_port_t p)
{
	return (p == BSP_PD_PORT2) ? 1u : 0u;
}

static bool vbuspg_debounce(bsp_pd_port_t p, bool raw)
{
	uint8_t idx = port_to_idx(p);

	if (raw)
	{
		if (s_vbuspg_cnt[idx] < PD_VBUSPG_DB_COUNT_MAX)
		{
			s_vbuspg_cnt[idx]++;
		}
	}
	else
	{
		if (s_vbuspg_cnt[idx] > 0u)
		{
			s_vbuspg_cnt[idx]--;
		}
	}

	if (s_vbuspg_cnt[idx] == PD_VBUSPG_DB_COUNT_MAX)
	{
		s_vbuspg_db[idx] = true;
	}
	else if (s_vbuspg_cnt[idx] == 0u)
	{
		s_vbuspg_db[idx] = false;
	}

	return s_vbuspg_db[idx];
}

static pd_level_t level_from_pins(bool pdo2, bool pdo3)
{
	if (!pdo2 && !pdo3)
	{
		return PD_LVL_5V;
	}

	if ( pdo2 && !pdo3)
	{
		return PD_LVL_PDO2;
	}

	if (!pdo2 &&  pdo3)
	{
		return PD_LVL_PDO3;
	}

	return PD_LVL_UNKNOWN;
}

static void read_rdo(bsp_pd_port_t p, pd_status_t *st)
{
	uint8_t b[4] = {0};
	if (BSP_STUSB4500_Read((bsp_stusb_port_t)p, STUSB_REG_RDO0, b, 4) != HAL_OK)
	{
		st->explicit_pd = false;
		st->rdo_obj_pos = 0;
		st->op_ma = 0;

		return;
	}

	uint32_t rdo = ((uint32_t)b[0]) |  ((uint32_t)b[1] << 8) |  ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
	uint8_t obj = (uint8_t)((rdo >> 28) & 0x7u);
	uint16_t op10mA = (uint16_t)(rdo & 0x3FFu);

	st->rdo_obj_pos = obj;
	st->op_ma = (uint16_t)(op10mA * 10u);
	st->explicit_pd = (obj >= 1u);
}

static void update_one(bsp_pd_port_t p, pd_status_t *st, bool readRdo)
{
	st->attached = BSP_PD_IsAttached(p);
	st->alert    = BSP_PD_HasAlert(p);
	{
		bool raw = BSP_PWR_VbusGood((uint8_t)p);
		st->vbus_pg = vbuspg_debounce(p, raw);
	}

	st->pdo2_pin = BSP_PD_ReadPDO2(p);
	st->pdo3_pin = BSP_PD_ReadPDO3(p);

	st->level = st->attached ? level_from_pins(st->pdo2_pin, st->pdo3_pin) : PD_LVL_NONE;

	if (readRdo && st->attached && st->vbus_pg)
	{
		read_rdo(p, st);
	}
	else
	{
		st->explicit_pd = false;
		st->rdo_obj_pos = 0;
		st->op_ma = 0;
	}
}

void PD_UpdateAll(bool read_rdo)
{
	update_one(BSP_PD_PORT1, &s_pd1, read_rdo);
	update_one(BSP_PD_PORT2, &s_pd2, read_rdo);
}

pd_status_t PD_Get(bsp_pd_port_t p)
{
	return (p == BSP_PD_PORT2) ? s_pd2 : s_pd1;
}
