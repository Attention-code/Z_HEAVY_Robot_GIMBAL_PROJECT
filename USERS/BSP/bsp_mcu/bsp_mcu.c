/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : bsp_mcu.c
  * @brief          : MCU peripheral initialization functions
  * @author         : GrassFan Wang
  * @date           : 2025/01/22
  * @version        : v1.0
  ******************************************************************************
  * @attention      : none
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "bsp_mcu.h"
#include "bsp_gpio.h"
#include "bsp_can.h"
#include "bsp_pwm.h"
#include "bsp_uart.h"
#include "bsp_adc.h"
#include "led.hpp"
#include "bsp_log.h"
#include "bmi088.h"
#include "usb_device.h"

/**
  * @brief Initializes the MCU.
  */
void MCU_Init(void)
{
  /* ----------------------- BSP Init ----------------------- */
  /* LED 最先初始化：上电先给一帧自检色，灯亮即说明指示灯通路正常，
     这样后续看到"灯不亮"就能直接判定为驱动/接线问题而非任务逻辑问题 */
  if (LED_Init() != 0) {
    BSP_LOG_ERROR("LED init failed: SPI6 not ready, check PA7(DIN) and 5V supply");
  }
  BSP_PWM_Init();
	BSP_GPIO_Init();
  BSP_FDCAN_Init();
  BSP_USART_Init();
	BSP_ADC_Init();
	MX_USB_DEVICE_Init();
  /* ----------------------- Device Init ----------------------- */
  BMI088_Init();
}
//------------------------------------------------------------------------------
