/**
 * @file    bsp.c
 * @brief   Board support package implementation.
 *
 * Layer:    USR
 * Module:   BSP
 *
 * Summary:
 *   - Implements the BSP module behavior declared in the corresponding header(s).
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

#include "bsp.h"
#include "stm32h7rsxx_hal.h"

/* ---------- small helpers ---------- */
static inline bool active_to_raw(const bsp_pin_desc_t* d, bool active)
{
	const bool active_raw = (d->active_pol == BSP_ACTIVE_HIGH);

	return active ? active_raw : !active_raw;
}

/* ---------- pin table (match CubeMX labels) ---------- */
static const bsp_pin_desc_t s_pin[BSP_SIG_COUNT] = {
  /* Enables: active-high, default OFF (LOW) */
  [BSP_SIG_DAC_MUX_EN]  = { "DAC_MUX_EN",  DAC_MUX_EN_GPIO_Port,  DAC_MUX_EN_Pin,  BSP_DIR_OUTPUT, BSP_ACTIVE_HIGH, BSP_EN_DEFAULT_RAW },
  [BSP_SIG_AN3V_EN]     = { "AN3V_EN",     AN3V_EN_GPIO_Port,     AN3V_EN_Pin,     BSP_DIR_OUTPUT, BSP_ACTIVE_HIGH, BSP_EN_DEFAULT_RAW },
  [BSP_SIG_AN12V_nEN]   = { "AN12V_nEN",   AN12V_nEN_GPIO_Port,   AN12V_nEN_Pin,   BSP_DIR_OUTPUT, BSP_ACTIVE_LOW,  BSP_NEN_DEFAULT_RAW },
  [BSP_SIG_AP12V_nEN]   = { "AP12V_nEN",   AP12V_nEN_GPIO_Port,   AP12V_nEN_Pin,   BSP_DIR_OUTPUT, BSP_ACTIVE_LOW,  BSP_NEN_DEFAULT_RAW },

  /* USB: MUX raw select; nEN active-low, default disabled (HIGH) */
  [BSP_SIG_USB_MUX] = { "USB_MUX", USB_MUX_GPIO_Port, USB_MUX_Pin, BSP_DIR_OUTPUT, BSP_ACTIVE_HIGH, 0u },
  [BSP_SIG_USB_nEN] = { "USB_nEN", USB_nEN_GPIO_Port, USB_nEN_Pin, BSP_DIR_OUTPUT, BSP_ACTIVE_LOW,  BSP_NEN_DEFAULT_RAW },

  /* LEDs: active-high, default off */
  [BSP_SIG_RGB_R]     = { "RGB_Red",    RGB_Red_GPIO_Port,    RGB_Red_Pin,    BSP_DIR_OUTPUT, BSP_ACTIVE_HIGH, BSP_LED_DEFAULT_RAW },
  [BSP_SIG_RGB_G]     = { "RGB_Green",  RGB_Green_GPIO_Port,  RGB_Green_Pin,  BSP_DIR_OUTPUT, BSP_ACTIVE_HIGH, BSP_LED_DEFAULT_RAW },
  [BSP_SIG_RGB_B]     = { "RGB_Blue",   RGB_Blue_GPIO_Port,   RGB_Blue_Pin,   BSP_DIR_OUTPUT, BSP_ACTIVE_HIGH, BSP_LED_DEFAULT_RAW },
  [BSP_SIG_SINGLE_LED]= { "Single_LED", Single_LED_GPIO_Port, Single_LED_Pin, BSP_DIR_OUTPUT, BSP_ACTIVE_HIGH, BSP_LED_DEFAULT_RAW },

  /* Key: I_nKey, pressed when LOW */
  [BSP_SIG_I_nKEY]    = { "I_nKey", I_nKey_GPIO_Port, I_nKey_Pin, BSP_DIR_INPUT, BSP_ACTIVE_LOW, 0u },

  /* Status inputs: assume HIGH means good */
  [BSP_SIG_VDD3V_PG]  = { "VDD3V_PG", VDD3V_PG_GPIO_Port, VDD3V_PG_Pin, BSP_DIR_INPUT, BSP_ACTIVE_HIGH, 0u },
  [BSP_SIG_VSYS_ST]   = { "VSYS_ST",  VSYS_ST_GPIO_Port,  VSYS_ST_Pin,  BSP_DIR_INPUT, BSP_ACTIVE_HIGH, 0u },
  [BSP_SIG_AN3V_PG]   = { "AN3V_PG",  AN3V_PG_GPIO_Port,  AN3V_PG_Pin,  BSP_DIR_INPUT, BSP_ACTIVE_HIGH, 0u },
  [BSP_SIG_VBUS_PG1]  = { "VBUS_PG1", VBUS_PG1_GPIO_Port, VBUS_PG1_Pin, BSP_DIR_INPUT, BSP_ACTIVE_HIGH, 0u },
  [BSP_SIG_VBUS_PG2]  = { "VBUS_PG2", VBUS_PG2_GPIO_Port, VBUS_PG2_Pin, BSP_DIR_INPUT, BSP_ACTIVE_HIGH, 0u },

  /* PD reset: asserted HIGH (default LOW released) */
  [BSP_SIG_PD_RST1]   = { "PD_RST1", PD_RST1_GPIO_Port, PD_RST1_Pin, BSP_DIR_OUTPUT, BSP_ACTIVE_HIGH, 0u },
  [BSP_SIG_PD_RST2]   = { "PD_RST2", PD_RST2_GPIO_Port, PD_RST2_Pin, BSP_DIR_OUTPUT, BSP_ACTIVE_HIGH, 0u },

  /* PD inputs: nINT / nAttach are active-low */
  [BSP_SIG_PD_nINT1]    = { "PD_nINT1",    PD_nINT1_GPIO_Port,    PD_nINT1_Pin,    BSP_DIR_INPUT, BSP_ACTIVE_LOW, 0u },
  [BSP_SIG_PD_nINT2]    = { "PD_nINT2",    PD_nINT2_GPIO_Port,    PD_nINT2_Pin,    BSP_DIR_INPUT, BSP_ACTIVE_LOW, 0u },
  [BSP_SIG_PD_nAttach1] = { "PD_nAttach1", PD_nAttach1_GPIO_Port, PD_nAttach1_Pin, BSP_DIR_INPUT, BSP_ACTIVE_LOW, 0u },
  [BSP_SIG_PD_nAttach2] = { "PD_nAttach2", PD_nAttach2_GPIO_Port, PD_nAttach2_Pin, BSP_DIR_INPUT, BSP_ACTIVE_LOW, 0u },

  /* PD state pins (treat raw HIGH as true) */
  [BSP_SIG_PD_GPIO1]  = { "PD_GPIO1", PD_GPIO1_GPIO_Port, PD_GPIO1_Pin, BSP_DIR_INPUT, BSP_ACTIVE_HIGH, 0u },
  [BSP_SIG_PD_GPIO2]  = { "PD_GPIO2", PD_GPIO2_GPIO_Port, PD_GPIO2_Pin, BSP_DIR_INPUT, BSP_ACTIVE_HIGH, 0u },
  [BSP_SIG_PD_PDO21]  = { "PD_PDO21", PD_PDO21_GPIO_Port, PD_PDO21_Pin, BSP_DIR_INPUT, BSP_ACTIVE_HIGH, 0u },
  [BSP_SIG_PD_PDO22]  = { "PD_PDO22", PD_PDO22_GPIO_Port, PD_PDO22_Pin, BSP_DIR_INPUT, BSP_ACTIVE_HIGH, 0u },
  [BSP_SIG_PD_PDO31]  = { "PD_PDO31", PD_PDO31_GPIO_Port, PD_PDO31_Pin, BSP_DIR_INPUT, BSP_ACTIVE_HIGH, 0u },
  [BSP_SIG_PD_PDO32]  = { "PD_PDO32", PD_PDO32_GPIO_Port, PD_PDO32_Pin, BSP_DIR_INPUT, BSP_ACTIVE_HIGH, 0u },

  /* Fast controls (n* default HIGH de-assert) */
  [BSP_SIG_PIX_ADD_nSTB]= { "PIX_ADD_nSTB", PIX_ADD_nSTB_GPIO_Port, PIX_ADD_nSTB_Pin, BSP_DIR_OUTPUT, BSP_ACTIVE_LOW, BSP_N_DEFAULT_RAW },
  [BSP_SIG_CHG_STB_nL]  = { "CHG_STB_nL",   CHG_STB_nL_GPIO_Port,   CHG_STB_nL_Pin,   BSP_DIR_OUTPUT, BSP_ACTIVE_LOW, BSP_N_DEFAULT_RAW },
  [BSP_SIG_CHG_STB_nH]  = { "CHG_STB_nH",   CHG_STB_nH_GPIO_Port,   CHG_STB_nH_Pin,   BSP_DIR_OUTPUT, BSP_ACTIVE_LOW, BSP_N_DEFAULT_RAW },

  [BSP_SIG_Ele_Polarity]= { "Ele_Polarity", Ele_Polarity_GPIO_Port, Ele_Polarity_Pin, BSP_DIR_OUTPUT, BSP_ACTIVE_HIGH, (uint8_t)BSP_ELE_POL_DEFAULT_RAW },

  [BSP_SIG_DAC_nLDAC1]  = { "DAC_nLDAC1", DAC_nLDAC1_GPIO_Port, DAC_nLDAC1_Pin, BSP_DIR_OUTPUT, BSP_ACTIVE_LOW, BSP_N_DEFAULT_RAW },
  [BSP_SIG_DAC_nLDAC2]  = { "DAC_nLDAC2", DAC_nLDAC2_GPIO_Port, DAC_nLDAC2_Pin, BSP_DIR_OUTPUT, BSP_ACTIVE_LOW, BSP_N_DEFAULT_RAW },
  [BSP_SIG_DAC_nLDAC3]  = { "DAC_nLDAC3", DAC_nLDAC3_GPIO_Port, DAC_nLDAC3_Pin, BSP_DIR_OUTPUT, BSP_ACTIVE_LOW, BSP_N_DEFAULT_RAW },
  [BSP_SIG_DAC_nCLR]    = { "DAC_nCLR",   DAC_nCLR_GPIO_Port,   DAC_nCLR_Pin,   BSP_DIR_OUTPUT, BSP_ACTIVE_LOW, BSP_N_DEFAULT_RAW },
};

const bsp_pin_desc_t* BSP_Pin(bsp_sig_t id)
{
	if ((uint32_t)id >= (uint32_t)BSP_SIG_COUNT)
	{
		return 0;
	}

	return &s_pin[id];
}

void BSP_WriteRaw(bsp_sig_t id, bool level)
{
	const bsp_pin_desc_t* d = BSP_Pin(id);

	if (!d || d->dir != BSP_DIR_OUTPUT)
	{
		return;
	}

	HAL_GPIO_WritePin(d->port, d->pin, level ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

bool BSP_ReadRaw(bsp_sig_t id)
{
	const bsp_pin_desc_t* d = BSP_Pin(id);

	if (!d)
	{
		return false;
	}

	return (HAL_GPIO_ReadPin(d->port, d->pin) == GPIO_PIN_SET);
}

void BSP_WriteActive(bsp_sig_t id, bool active)
{
	const bsp_pin_desc_t* d = BSP_Pin(id);

	if (!d || d->dir != BSP_DIR_OUTPUT)
	{
		return;
	}

  BSP_WriteRaw(id, active_to_raw(d, active));
}

bool BSP_ReadActive(bsp_sig_t id)
{
	const bsp_pin_desc_t* d = BSP_Pin(id);

	if (!d)
	{
		return false;
	}

	const bool raw = BSP_ReadRaw(id);
	const bool active_raw = (d->active_pol == BSP_ACTIVE_HIGH);

	return (raw == active_raw);
}

void BSP_InitSafeState(void)
{
	/* Re-apply CubeMX-safe defaults (2nd insurance). */
	for (uint32_t i = 0; i < (uint32_t)BSP_SIG_COUNT; i++)
	{
		const bsp_pin_desc_t* d = &s_pin[i];

		if (d->dir == BSP_DIR_OUTPUT)
		{
			BSP_WriteRaw((bsp_sig_t)i, d->default_raw ? true : false);
		}
	}
}

/* ---------------- Domain helpers ---------------- */
void BSP_DelayMs(uint32_t ms)
{
    HAL_Delay(ms);
}

void BSP_PWR_SetAn3v(bool on)
{
	BSP_WriteActive(BSP_SIG_AN3V_EN, on);
}

void BSP_PWR_SetAn12v(bool on)
{
	BSP_WriteActive(BSP_SIG_AN12V_nEN, on);
}

void BSP_PWR_SetAp12v(bool on)
{
	BSP_WriteActive(BSP_SIG_AP12V_nEN, on);
}

void BSP_PWR_SetDacMux(bool on)
{
	BSP_WriteActive(BSP_SIG_DAC_MUX_EN, on);
}

bool BSP_PWR_Vdd3v3Good(void)
{
	return BSP_ReadActive(BSP_SIG_VDD3V_PG);
}

bool BSP_PWR_VsysGood(void)
{
	return BSP_ReadActive(BSP_SIG_VSYS_ST);
}

bool BSP_PWR_An3vGood(void)
{
	return BSP_ReadActive(BSP_SIG_AN3V_PG);
}

bool BSP_PWR_VbusGood(uint8_t port1or2)
{
  return (port1or2 == 2u) ? BSP_ReadActive(BSP_SIG_VBUS_PG2) : BSP_ReadActive(BSP_SIG_VBUS_PG1);
}

void BSP_USB_Select(bsp_usb_path_t path)
{
	BSP_WriteRaw(BSP_SIG_USB_MUX, (path == BSP_USB_PATH_B));
}

bsp_usb_path_t BSP_USB_GetSelected(void)
{
	return BSP_ReadRaw(BSP_SIG_USB_MUX) ? BSP_USB_PATH_B : BSP_USB_PATH_A;
}

void BSP_USB_Enable(bool en)
{
	BSP_WriteActive(BSP_SIG_USB_nEN, en); 					/* nEN active-low */
}

void BSP_LED_Single(bool on)
{
	BSP_WriteActive(BSP_SIG_SINGLE_LED, on);
}

void BSP_LED_RGB(bool r, bool g, bool b)
{
	BSP_WriteActive(BSP_SIG_RGB_R, r);
	BSP_WriteActive(BSP_SIG_RGB_G, g);
	BSP_WriteActive(BSP_SIG_RGB_B, b);
}

bool BSP_KEY_IsPressed(void)
{
	return BSP_ReadActive(BSP_SIG_I_nKEY);
}

void BSP_PD_Reset(bsp_pd_port_t p, bool asserted)
{
	BSP_WriteActive((p == BSP_PD_PORT2) ? BSP_SIG_PD_RST2 : BSP_SIG_PD_RST1, asserted);
}

bool BSP_PD_HasAlert(bsp_pd_port_t p)
{
	return BSP_ReadActive((p == BSP_PD_PORT2) ? BSP_SIG_PD_nINT2 : BSP_SIG_PD_nINT1);
}

bool BSP_PD_IsAttached(bsp_pd_port_t p)
{
	return BSP_ReadActive((p == BSP_PD_PORT2) ? BSP_SIG_PD_nAttach2 : BSP_SIG_PD_nAttach1);
}

bool BSP_PD_ReadGPIO(bsp_pd_port_t p)
{
	return BSP_ReadRaw((p == BSP_PD_PORT2) ? BSP_SIG_PD_GPIO2 : BSP_SIG_PD_GPIO1);
}

bool BSP_PD_ReadPDO2(bsp_pd_port_t p)
{
	return BSP_ReadRaw((p == BSP_PD_PORT2) ? BSP_SIG_PD_PDO22 : BSP_SIG_PD_PDO21);
}

bool BSP_PD_ReadPDO3(bsp_pd_port_t p)
{
	return BSP_ReadRaw((p == BSP_PD_PORT2) ? BSP_SIG_PD_PDO32 : BSP_SIG_PD_PDO31);
}

void BSP_ElePol_SetRaw(bool pol)
{
	BSP_WriteRaw(BSP_SIG_Ele_Polarity, pol);
}
