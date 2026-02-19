/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    gpio.c
  * @brief   This file provides code for the configuration
  *          of all used GPIO pins.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "gpio.h"

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/*----------------------------------------------------------------------------*/
/* Configure GPIO                                                             */
/*----------------------------------------------------------------------------*/
/* USER CODE BEGIN 1 */

/* USER CODE END 1 */

/** Configure pins
*/
void MX_GPIO_Init(void)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOM_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, DAC_MUX_EN_Pin|PD_RST1_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(AN12V_nEN_GPIO_Port, AN12V_nEN_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, AP12V_nEN_Pin|CHG_STB_nL_Pin|DAC_nLDAC2_Pin|DAC_nLDAC3_Pin
                          |DAC_nLDAC1_Pin|DAC_nCLR_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(PIX_ADD_nSTB_GPIO_Port, PIX_ADD_nSTB_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, Ele_Polarity_Pin|Single_LED_Pin|USB_MUX_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, CHG_STB_nH_Pin|USB_nEN_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, RGB_Blue_Pin|RGB_Green_Pin|RGB_Red_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(PD_RST2_GPIO_Port, PD_RST2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(AN3V_EN_GPIO_Port, AN3V_EN_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : DAC_MUX_EN_Pin PD_RST1_Pin */
  GPIO_InitStruct.Pin = DAC_MUX_EN_Pin|PD_RST1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : AN12V_nEN_Pin */
  GPIO_InitStruct.Pin = AN12V_nEN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(AN12V_nEN_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : AP12V_nEN_Pin */
  GPIO_InitStruct.Pin = AP12V_nEN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(AP12V_nEN_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : CHG_STB_nL_Pin DAC_nLDAC2_Pin DAC_nLDAC3_Pin DAC_nLDAC1_Pin
                           DAC_nCLR_Pin */
  GPIO_InitStruct.Pin = CHG_STB_nL_Pin|DAC_nLDAC2_Pin|DAC_nLDAC3_Pin|DAC_nLDAC1_Pin
                          |DAC_nCLR_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : PIX_ADD_nSTB_Pin */
  GPIO_InitStruct.Pin = PIX_ADD_nSTB_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(PIX_ADD_nSTB_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : Ele_Polarity_Pin */
  GPIO_InitStruct.Pin = Ele_Polarity_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
  HAL_GPIO_Init(Ele_Polarity_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : CHG_STB_nH_Pin */
  GPIO_InitStruct.Pin = CHG_STB_nH_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
  HAL_GPIO_Init(CHG_STB_nH_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : RGB_Blue_Pin RGB_Green_Pin RGB_Red_Pin */
  GPIO_InitStruct.Pin = RGB_Blue_Pin|RGB_Green_Pin|RGB_Red_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : Single_LED_Pin */
  GPIO_InitStruct.Pin = Single_LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(Single_LED_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : I_nKey_Pin VDD3V_PG_Pin VSYS_ST_Pin AN3V_PG_Pin */
  GPIO_InitStruct.Pin = I_nKey_Pin|VDD3V_PG_Pin|VSYS_ST_Pin|AN3V_PG_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pin : USB_MUX_Pin */
  GPIO_InitStruct.Pin = USB_MUX_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(USB_MUX_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : USB_nEN_Pin */
  GPIO_InitStruct.Pin = USB_nEN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(USB_nEN_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : PD_RST2_Pin */
  GPIO_InitStruct.Pin = PD_RST2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(PD_RST2_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : PD_PDO22_Pin PD_GPIO2_Pin PD_PDO32_Pin */
  GPIO_InitStruct.Pin = PD_PDO22_Pin|PD_GPIO2_Pin|PD_PDO32_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOM, &GPIO_InitStruct);

  /*Configure GPIO pin : PD_nAttach2_Pin */
  GPIO_InitStruct.Pin = PD_nAttach2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(PD_nAttach2_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : VBUS_PG2_Pin */
  GPIO_InitStruct.Pin = VBUS_PG2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(VBUS_PG2_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : PD_nINT2_Pin */
  GPIO_InitStruct.Pin = PD_nINT2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(PD_nINT2_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : AN3V_EN_Pin */
  GPIO_InitStruct.Pin = AN3V_EN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(AN3V_EN_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : VBUS_PG1_Pin */
  GPIO_InitStruct.Pin = VBUS_PG1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(VBUS_PG1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : PD_nINT1_Pin */
  GPIO_InitStruct.Pin = PD_nINT1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(PD_nINT1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : PD_nAttach1_Pin */
  GPIO_InitStruct.Pin = PD_nAttach1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(PD_nAttach1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : PD_PDO31_Pin */
  GPIO_InitStruct.Pin = PD_PDO31_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(PD_PDO31_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : PD_GPIO1_Pin PD_PDO21_Pin */
  GPIO_InitStruct.Pin = PD_GPIO1_Pin|PD_PDO21_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI0_IRQn, 12, 0);
  HAL_NVIC_EnableIRQ(EXTI0_IRQn);

  HAL_NVIC_SetPriority(EXTI1_IRQn, 13, 0);
  HAL_NVIC_EnableIRQ(EXTI1_IRQn);

  HAL_NVIC_SetPriority(EXTI2_IRQn, 13, 0);
  HAL_NVIC_EnableIRQ(EXTI2_IRQn);

  HAL_NVIC_SetPriority(EXTI7_IRQn, 12, 0);
  HAL_NVIC_EnableIRQ(EXTI7_IRQn);

}

/* USER CODE BEGIN 2 */

/* USER CODE END 2 */
