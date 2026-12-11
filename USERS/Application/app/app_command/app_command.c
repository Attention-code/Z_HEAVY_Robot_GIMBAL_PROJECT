/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : app_command.c
  * @brief          : 命令应用模块实现
  * @note           : 参照 RoboNava_ECF 的 app_command 思路：
  *                   通道归一化 -> 按速率累积目标角 -> 俯仰限幅 -> 发布指令。
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "app_command.h"
#include "app_gimbal/app_gimbal.h"
#include "Ix6_Remote.h"
#include "math.h"
#include "string.h"

/* Exported defines ------------------------------------------------------------*/
/**
 * @brief i6x 遥控失联判定周期 [周期数] 1kHz 循环下约 50ms 无新帧判失联
 */
#define APP_I6X_LOST_COUNT  50U

/* Externs -------------------------------------------------------------------*/
/**
 * @brief 命令模块运行时实例。
 */
Command_Info_Typedef Command_Info;

/* Private function prototypes ------------------------------------------------*/
static float Command_Scale_Channel(float Value,float Maximum_Offset);

/* Public API -----------------------------------------------------------------*/
/**
  * @brief  初始化命令模块（拷贝静态配置）。
  */
void Command_Init(const Command_Config_Typedef *Config)
{
	memset(&Command_Info,0,sizeof(Command_Info_Typedef));

	Command_Info.Config = *Config;
	Command_Info.Initialized = true;
}
//------------------------------------------------------------------------------

/**
  * @brief  执行一个命令转换周期 读取遥控输入并发布云台/发射指令.
  * @note   遥控失联时通道清零 云台与摩擦轮同时失能.
  * @param  Delta_Time 距上次调用的经过时间 [s].
  * @param  Gimbal_Feedback 云台反馈 可为 NULL.
  */
void Command_Update(float Delta_Time,const Gimbal_Feedback_Typedef *Gimbal_Feedback)
{
	float Channel_Yaw = 0.f;
	float Channel_Pitch = 0.f;

	/* 遥控在线判定: frame_cnt 持续增长且无失控标志 */
	if(i6x_ctrl.frame_cnt != Command_Info.Last_Frame_Cnt)
	{
		Command_Info.Last_Frame_Cnt = i6x_ctrl.frame_cnt;
		Command_Info.Lost_Count = 0;
	}
	else if(Command_Info.Lost_Count < APP_I6X_LOST_COUNT)
	{
		Command_Info.Lost_Count++;
	}
	Command_Info.Output.Online = Command_Info.Initialized &&
		                           (Command_Info.Lost_Count < APP_I6X_LOST_COUNT) &&
		                           (i6x_ctrl.failsafe == 0u);

	/* 使能上升沿(上电首次在线/失联恢复) 目标角跟随当前姿态 避免猛转 */
	if(Command_Info.Output.Online && !Command_Info.Last_Online &&
		 Gimbal_Feedback != NULL)
	{
		Command_Info.Yaw_Target   = Gimbal_Feedback->Yaw_Angle;
		Command_Info.Pitch_Target = Gimbal_Feedback->Pitch_Angle;
	}
	Command_Info.Last_Online = Command_Info.Output.Online;

	if(Command_Info.Output.Online)
	{
		/* 通道已由 i6x 模块映射到 [-660,660] 归一化到 [-1,1]
		   右摇杆: CH1=偏航
		   俯仰: 左摇杆 CH3 仅在 SWA/SWB 同时上档(=1)时生效 否则目标角跟随当前姿态 */
		Channel_Yaw = Command_Scale_Channel((float)i6x_ctrl.ch[I6X_CH_RIGHT_X],Command_Info.Config.Channel_Maximum_Offset);

		if((i6x_ctrl.s[I6X_SW_A] == I6X_SW_UP) && (i6x_ctrl.s[I6X_SW_B] == I6X_SW_UP))
		{
			Channel_Pitch = -Command_Scale_Channel((float)i6x_ctrl.ch[I6X_CH_LEFT_Y],Command_Info.Config.Channel_Maximum_Offset);
		}
	}

	/* 按通道速率累积云台目标角（偏航使用 IMU 连续角 无需回绕）
	   双轴无输入时(上电/失联/拨杆锁定) 目标角持续跟随当前姿态(陀螺仪位置即目标角)
	   手掰云台时闭环速度项产生阻尼力矩 用于观察电机响应曲线 */
	if(Channel_Yaw == 0.f && Gimbal_Feedback != NULL)
	{
		Command_Info.Yaw_Target = Gimbal_Feedback->Yaw_Angle;
	}
	else
	{
		Command_Info.Yaw_Target += Channel_Yaw * Command_Info.Config.Maximum_Yaw_Speed * Delta_Time;
	}

	if(Channel_Pitch == 0.f && Gimbal_Feedback != NULL)
	{
		Command_Info.Pitch_Target = Gimbal_Feedback->Pitch_Angle;
	}
	else
	{
		Command_Info.Pitch_Target += Channel_Pitch * Command_Info.Config.Maximum_Pitch_Speed * Delta_Time;
	}
	Command_Info.Yaw_Target += Channel_Yaw * Command_Info.Config.Maximum_Yaw_Speed * Delta_Time;

	/* 俯仰目标角限幅（机械限位范围内） */
	if(Command_Info.Pitch_Target > Command_Info.Config.Maximum_Pitch_Angle)
	{
		Command_Info.Pitch_Target = Command_Info.Config.Maximum_Pitch_Angle;
	}
	else if(Command_Info.Pitch_Target < Command_Info.Config.Minimum_Pitch_Angle)
	{
		Command_Info.Pitch_Target = Command_Info.Config.Minimum_Pitch_Angle;
	}

	/* 云台指令：遥控在线时使能 */
	Command_Info.Output.Gimbal.Enabled      = Command_Info.Output.Online;
	Command_Info.Output.Gimbal.Yaw_Target   = Command_Info.Yaw_Target;
	Command_Info.Output.Gimbal.Pitch_Target = Command_Info.Pitch_Target;

	/* 发射机构指令：SWA/SWB/SWD 三杆同时置上档开启摩擦轮 */
	Command_Info.Output.Shooter.Friction_Enabled   = Command_Info.Output.Online &&
		                                             (i6x_ctrl.s[I6X_SW_A] == I6X_SW_UP) &&
		                                             (i6x_ctrl.s[I6X_SW_B] == I6X_SW_UP) &&
		                                             (i6x_ctrl.s[I6X_SW_D] == I6X_SW_UP);
	Command_Info.Output.Shooter.Friction_Speed_RPM = Command_Info.Config.Friction_Wheel_Speed_RPM;
}
//------------------------------------------------------------------------------

/**
  * @brief  读取最近一次发布的输出指令.
  */
const Command_Output_Typedef *Command_Get_Output(void)
{
	return Command_Info.Initialized ? &Command_Info.Output : NULL;
}
//------------------------------------------------------------------------------

/**
  * @brief  将通道值限幅后归一化到 [-1, 1] 中值附近死区内输出 0（补偿摇杆回中误差）.
  */
static float Command_Scale_Channel(float Value,float Maximum_Offset)
{
	if(Value > Maximum_Offset)
	{
		Value = Maximum_Offset;
	}
	else if(Value < -Maximum_Offset)
	{
		Value = -Maximum_Offset;
	}

	if((Value < Command_Info.Config.Channel_Deadband) &&
	   (Value > -Command_Info.Config.Channel_Deadband))
	{
		return 0.f;
	}

	return Value / Maximum_Offset;
}
//------------------------------------------------------------------------------
