/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : app_shooter.c
  * @brief          : 发射机构应用模块实现
  * @note           : 失能时清除速度环并输出零电流 使能时双轮速度环闭环。
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "app_shooter.h"
#include "Motor.h"

/* Externs -------------------------------------------------------------------*/
/**
 * @brief 发射机构运行时实例。
 */
Shooter_Info_Typedef Shooter_Info;

/**
 * @brief 双摩擦轮方向符号 双轮同速反转 CAN ID 1(0x201)安装方向相反 取-1。
 */
static const float Wheel_Direction[2] = {-1.f, 1.f};

/* Public API -----------------------------------------------------------------*/
/**
  * @brief  初始化发射机构模块（拷贝配置并初始化摩擦轮速度环）。
  */
void Shooter_Init(const Shooter_Config_Typedef *Config)
{
	memset(&Shooter_Info,0,sizeof(Shooter_Info_Typedef));

	Shooter_Info.Config = *Config;

	/* 初始化双摩擦轮速度环 */
	PID_Init(&Shooter_Info.Friction_PID[0],PID_VELOCITY,Shooter_Info.Config.Friction_SpeedParam);
	PID_Init(&Shooter_Info.Friction_PID[1],PID_VELOCITY,Shooter_Info.Config.Friction_SpeedParam);

	Shooter_Info.Initialized = true;
}
//------------------------------------------------------------------------------

/**
  * @brief  执行一个发射机构控制周期 计算双摩擦轮电流指令.
  * @param  Command 发射机构指令（app_command 发布）.
  */
void Shooter_Update(const Shooter_Command_Typedef *Command)
{
	uint8_t i;

	/* 更新发射机构反馈 按方向符号归一为正值方向 */
	for(i = 0; i < 2; i++)
	{
		Shooter_Info.Feedback.Wheel_Velocity[i] = Wheel_Direction[i] * Friction_Wheel_Motor[i].Data.Velocity;
	}
	Shooter_Info.Feedback.Motors_Online = Friction_Wheel_Motor[0].Data.Initlized &&
		                                  Friction_Wheel_Motor[1].Data.Initlized;

	/* 未初始化或失能时清除速度环 输出零电流 */
	if((Shooter_Info.Initialized == false) || (Command == NULL) || (Command->Friction_Enabled == false))
	{
		Shooter_Info.Friction_PID[0].PID_Calc_Clear(&Shooter_Info.Friction_PID[0]);
		Shooter_Info.Friction_PID[1].PID_Calc_Clear(&Shooter_Info.Friction_PID[1]);

		Shooter_Info.Output.Current[0] = 0;
		Shooter_Info.Output.Current[1] = 0;
		return;
	}

	/* 双摩擦轮速度环闭环 输出为 C620 电流指令 */
	for(i = 0; i < 2; i++)
	{
		float Output = PID_Calculate(&Shooter_Info.Friction_PID[i],
		                             Command->Friction_Speed_RPM,
		                             Shooter_Info.Feedback.Wheel_Velocity[i]);

		/* 输出电流限幅 */
		if(Output > Shooter_Info.Config.Friction_Current_Limit)
		{
			Output = Shooter_Info.Config.Friction_Current_Limit;
		}
		else if(Output < -Shooter_Info.Config.Friction_Current_Limit)
		{
			Output = -Shooter_Info.Config.Friction_Current_Limit;
		}

		Shooter_Info.Output.Current[i] = (int16_t)(Wheel_Direction[i] * Output);
	}
}
//------------------------------------------------------------------------------

/**
  * @brief  读取最近一次发射机构反馈.
  */
const Shooter_Feedback_Typedef *Shooter_Get_Feedback(void)
{
	return Shooter_Info.Initialized ? &Shooter_Info.Feedback : NULL;
}
//------------------------------------------------------------------------------
