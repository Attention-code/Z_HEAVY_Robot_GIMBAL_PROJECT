/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Detect_Task.h
  * @brief          : Detect task
  * @author         : GrassFan Wang
  * @date           : 2025/01/22
  * @version        : v1.0
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "cmsis_os.h"
#include "Detect_Task.h"
#include "Control_Task.h"
#include "Ix6_Remote.h"
#include "bsp_gpio.h"
#include "led.hpp"
#include "bsp_log.h"

/**
  * @note turn on:  800
	*       turn off: 4150
	*/

/**
  * @brief LED 心跳检查周期 [ms] 任务存活检测 + WS2812 刷新
  */
#define DETECT_LED_HEARTBEAT_PERIOD  100U

/* USER CODE BEGIN Header_Detect_Task */
/**
* @brief Function implementing the StartDetectTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Detect_Task */
void Detect_Task(void const * argument)
{
  /* USER CODE BEGIN Detect_Task */
	uint32_t systick = 0;
	uint32_t last_led_tick = 0;


  /* Infinite loop */
  for(;;)
  {

    /* 周期刷新任务存活指示灯: 全存活=彩虹呼吸灯 有任务超时=红灯闪烁
     * 注意: 这里必须用"距上次刷新的时间差"判断，不能用 systick % 周期 == 0。
     *       osDelay(1) 的实际步进会跨 tick，一旦跳过了整除点，心跳就再也不刷新，
     *       表现为 LED 停在某一帧甚至完全不亮。 */
    systick = osKernelSysTick();
    if((systick - last_led_tick) >= DETECT_LED_HEARTBEAT_PERIOD)
    {
      last_led_tick = systick;

      LED_Heartbeat();
    }

    osDelay(1);
  }
  /* USER CODE END Detect_Task */
}



