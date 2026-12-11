/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Control_Task.h
  * @brief          : Control task
  * @note           : 云台应用层任务 云台/发射机构控制逻辑位于 app 目录:
  *                   app_command -> app_gimbal / app_shooter.
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef CONTROL_TASK_H
#define CONTROL_TASK_H

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"
#include "stdbool.h"

/* Exported functions prototypes ---------------------------------------------*/
/**
 * @brief Function implementing the Start_Control_Task thread.
 */
extern void Control_Task(void const * argument);

#endif //CONTROL_TASK_H
