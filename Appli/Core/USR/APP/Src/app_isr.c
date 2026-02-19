/**
 * @file    app_isr.c
 * @brief   app_isr module implementation.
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

#include "app.h"
#include "app_evt.h"
#include "stm32h7rsxx_hal.h"

/* Timer call-backs */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	if (!htim)
	{
		return;
	}

	if (htim->Instance == TIM6)
	{
		APP_Isr_OnTim6();
	}
	else
	{
		if (htim->Instance == TIM7)
		{
			APP_Isr_OnTim7();
		}
	}
}

/* EXTI callback (PD_nINT / PD_nAttach etc.) */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
	(void)GPIO_Pin;

	APP_Isr_OnExti();
}
