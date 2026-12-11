/**
  ******************************************************************************
  * @file           : CAN_Task.c
  * @brief          : CAN task
  * @author         : GrassFam Wang
  * @date           : 2025/1/22
  * @version        : v1.1
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "cmsis_os.h"
#include "CAN_Task.h"
#include "Control_Task.h"
#include "INS_Task.h"
#include "Motor.h"
#include "bsp_can.h"
#include "app_gimbal/app_gimbal.h"
#include "app_shooter/app_shooter.h"
#include "led.hpp"

/* USER CODE BEGIN Header_CAN_Task */
/**
* @brief Function implementing the StartCANTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_CAN_Task */

 void CAN_Task(void const * argument)
{

  /* DM 电机使能重发周期 [ms] 电机使能丢失或未上电时自动重试 */
  #define DM_MOTOR_ENABLE_RETRY_PERIOD  100U

  TickType_t CAN_Task_SysTick = 0;

	for(;;)
  {

  CAN_Task_SysTick = osKernelSysTick();

	 /* 任务存活打卡 */
	 LED_TaskKick(LED_TASK_CAN);

	 /* DM 电机周期性重发使能命令 以反馈帧 State(1=enable) 确认使能成功
	    解决电机晚于控制板上电导致开机使能帧丢失的问题 */
	 if((CAN_Task_SysTick % DM_MOTOR_ENABLE_RETRY_PERIOD == 0) &&
		 (DM_Yaw_Motor.Data.Initlized == false || DM_Yaw_Motor.Data.State != 1))
	 {
		 DM_Motor_Command(&FDCAN2_TxFrame,&DM_Yaw_Motor,Motor_Enable);
	 }
	 if((CAN_Task_SysTick % DM_MOTOR_ENABLE_RETRY_PERIOD == 0) &&
		 (DM_Pitch_Motor.Data.Initlized == false || DM_Pitch_Motor.Data.State != 1))
	 {
		 DM_Motor_Command(&FDCAN2_TxFrame,&DM_Pitch_Motor,Motor_Enable);
	 }

	 // CAN-FD
	 /* pitch MIT kd=0.35 电机内部速度阻尼(参照H7调定值) 位置/目标速度为0 等效 kd*(0-V) 阻尼力矩 */
	 DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_Yaw_Motor,0,0,0,0,Gimbal_Info.Output.Torque_Yaw);
	 DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame,&DM_Pitch_Motor,0,0,0,0.35f,Gimbal_Info.Output.Torque_Pitch);

	 // 摩擦轮电流帧 0x200 (CAN_ID 1/2)
	 DJI_Motor_0x200_Send(&FDCAN1_TxFrame,Shooter_Info.Output.Current[0],Shooter_Info.Output.Current[1],0,0);

	 if(CAN_Task_SysTick % 2 == 0){

	 //500Hz发送 请保证所有任务osDelay(1)

	 }
		osDelay(1);
  }

}


