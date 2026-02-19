/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32h7rsxx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define DAC_MUX_EN_Pin GPIO_PIN_4
#define DAC_MUX_EN_GPIO_Port GPIOA
#define PD_RST1_Pin GPIO_PIN_6
#define PD_RST1_GPIO_Port GPIOA
#define AN12V_nEN_Pin GPIO_PIN_7
#define AN12V_nEN_GPIO_Port GPIOA
#define AP12V_nEN_Pin GPIO_PIN_4
#define AP12V_nEN_GPIO_Port GPIOC
#define CHG_STB_nL_Pin GPIO_PIN_5
#define CHG_STB_nL_GPIO_Port GPIOC
#define PIX_ADD_nSTB_Pin GPIO_PIN_0
#define PIX_ADD_nSTB_GPIO_Port GPIOB
#define Ele_Polarity_Pin GPIO_PIN_10
#define Ele_Polarity_GPIO_Port GPIOD
#define CHG_STB_nH_Pin GPIO_PIN_13
#define CHG_STB_nH_GPIO_Port GPIOD
#define DAC_nLDAC2_Pin GPIO_PIN_6
#define DAC_nLDAC2_GPIO_Port GPIOC
#define DAC_nLDAC3_Pin GPIO_PIN_7
#define DAC_nLDAC3_GPIO_Port GPIOC
#define DAC_nLDAC1_Pin GPIO_PIN_8
#define DAC_nLDAC1_GPIO_Port GPIOC
#define DAC_nCLR_Pin GPIO_PIN_9
#define DAC_nCLR_GPIO_Port GPIOC
#define RGB_Blue_Pin GPIO_PIN_10
#define RGB_Blue_GPIO_Port GPIOC
#define RGB_Green_Pin GPIO_PIN_11
#define RGB_Green_GPIO_Port GPIOC
#define RGB_Red_Pin GPIO_PIN_12
#define RGB_Red_GPIO_Port GPIOC
#define Single_LED_Pin GPIO_PIN_0
#define Single_LED_GPIO_Port GPIOD
#define I_nKey_Pin GPIO_PIN_1
#define I_nKey_GPIO_Port GPIOD
#define USB_MUX_Pin GPIO_PIN_2
#define USB_MUX_GPIO_Port GPIOD
#define USB_nEN_Pin GPIO_PIN_3
#define USB_nEN_GPIO_Port GPIOD
#define VDD3V_PG_Pin GPIO_PIN_4
#define VDD3V_PG_GPIO_Port GPIOD
#define PD_RST2_Pin GPIO_PIN_0
#define PD_RST2_GPIO_Port GPIOM
#define PD_PDO22_Pin GPIO_PIN_1
#define PD_PDO22_GPIO_Port GPIOM
#define PD_nAttach2_Pin GPIO_PIN_2
#define PD_nAttach2_GPIO_Port GPIOM
#define PD_nAttach2_EXTI_IRQn EXTI2_IRQn
#define PD_GPIO2_Pin GPIO_PIN_3
#define PD_GPIO2_GPIO_Port GPIOM
#define PD_PDO32_Pin GPIO_PIN_14
#define PD_PDO32_GPIO_Port GPIOM
#define VBUS_PG2_Pin GPIO_PIN_13
#define VBUS_PG2_GPIO_Port GPIOM
#define VSYS_ST_Pin GPIO_PIN_5
#define VSYS_ST_GPIO_Port GPIOD
#define AN3V_PG_Pin GPIO_PIN_6
#define AN3V_PG_GPIO_Port GPIOD
#define PD_nINT2_Pin GPIO_PIN_7
#define PD_nINT2_GPIO_Port GPIOD
#define PD_nINT2_EXTI_IRQn EXTI7_IRQn
#define AN3V_EN_Pin GPIO_PIN_4
#define AN3V_EN_GPIO_Port GPIOB
#define VBUS_PG1_Pin GPIO_PIN_5
#define VBUS_PG1_GPIO_Port GPIOB
#define PD_nINT1_Pin GPIO_PIN_0
#define PD_nINT1_GPIO_Port GPIOE
#define PD_nINT1_EXTI_IRQn EXTI0_IRQn
#define PD_nAttach1_Pin GPIO_PIN_1
#define PD_nAttach1_GPIO_Port GPIOE
#define PD_nAttach1_EXTI_IRQn EXTI1_IRQn
#define PD_PDO31_Pin GPIO_PIN_2
#define PD_PDO31_GPIO_Port GPIOE
#define PD_GPIO1_Pin GPIO_PIN_6
#define PD_GPIO1_GPIO_Port GPIOB
#define PD_PDO21_Pin GPIO_PIN_7
#define PD_PDO21_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
