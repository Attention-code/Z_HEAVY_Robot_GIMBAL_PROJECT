/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : app_gimbal.c
  * @brief          : 云台应用模块实现
  * @note           : 参照 RoboNava_ECF 的 app_gimbal 思路：
  *                   失能时清除串级PID并输出零力矩 使能时以 IMU 姿态为反馈
  *                   串级计算双轴力矩 并发布云台反馈。
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "app_gimbal.h"
#include "Motor.h"
#include "INS_Task.h"
#include "Config.h"
#include "math.h"

/* Private defines --------------------------------------------------------------*/
/**
 * @brief 俯仰反馈陀螺仪野值限幅 [deg/s] 抑制SPI毛刺引起的大抽动.
 */
#define PITCH_GYRO_VALID_LIMIT   300.f

/**
 * @brief 俯仰调试低通系数 1kHz下截止约40Hz 仅作RTT观测 不参与闭环.
 */
#define PITCH_FOLLOW_LPF_ALPHA   0.2f

/**
 * @brief 偏航SMC陀螺仪低通系数 1kHz下截止约57Hz 抑制原始噪声引起的1kHz力矩抖动.
 */
#define YAW_GYRO_LPF_ALPHA       0.3f

/* Externs -------------------------------------------------------------------*/
/**
 * @brief 云台运行时实例。
 */
Gimbal_Info_Typedef Gimbal_Info;

/**
 * @brief 陀螺仪跟随测试低通后角速度 [deg/s] 调试用全局变量.
 */
float Pitch_Follow_Gyro_LPF = 0.f;

/**
 * @brief 偏航SMC用低通后角速度 [deg/s] 调试观测用全局变量.
 */
float Yaw_Gyro_SMC_LPF = 0.f;

/* Public API -----------------------------------------------------------------*/
/**
  * @brief  初始化云台模块（拷贝配置并初始化双轴串级PID）。
  */
void Gimbal_Init(const Gimbal_Config_Typedef *Config)
{
	memset(&Gimbal_Info,0,sizeof(Gimbal_Info_Typedef));

	Gimbal_Info.Config = *Config;

	/* 初始化双轴串级PID 角度环->角速度环 */
	Cascade_PID_Init(&Gimbal_Info.Yaw_Cascade,Gimbal_Info.Config.Yaw_AngleParam,Gimbal_Info.Config.Yaw_SpeedParam);
	Cascade_PID_Init(&Gimbal_Info.Pitch_Cascade,Gimbal_Info.Config.Pitch_AngleParam,Gimbal_Info.Config.Pitch_SpeedParam);

	/* 初始化偏航SMC滑模控制器 目标角运行时更新 */
	SMC_Init(&Gimbal_Info.Yaw_SMC_Ctl,
	         Gimbal_Info.Config.Yaw_SMC.C,
	         Gimbal_Info.Config.Yaw_SMC.K,
	         0.f,
	         Gimbal_Info.Config.Yaw_SMC.error_eps,
	         Gimbal_Info.Config.Yaw_SMC.q,
	         Gimbal_Info.Config.Yaw_SMC.p,
	         Gimbal_Info.Config.Yaw_SMC.u_max,
	         Gimbal_Info.Config.Yaw_SMC.J,
	         Gimbal_Info.Config.Yaw_SMC.epsilon);

	Gimbal_Info.Initialized = true;
}
//------------------------------------------------------------------------------

/**
  * @brief  执行一个云台控制周期 以IMU姿态为反馈计算双轴输出力矩.
  * @note   偏航使用 IMU 连续总角(Yaw_TolAngle)消除多圈跳变；
  *         重力补偿等前馈可直接对 Gimbal_Info.Pitch_Cascade.Speed_PID.Feedforward 赋值.
  * @param  Command 云台运动指令（app_command 发布）.
  */
void Gimbal_Update(const Gimbal_Command_Typedef *Command)
{
	/* 更新云台反馈（IMU 姿态） */
	Gimbal_Info.Feedback.Yaw_Angle    = INS_Info.Yaw_TolAngle;
	Gimbal_Info.Feedback.Pitch_Angle  = INS_Info.Pitch_Angle;
	Gimbal_Info.Feedback.Yaw_Gyro     = INS_Info.Yaw_Gyro;
	Gimbal_Info.Feedback.Pitch_Gyro   = INS_Info.Pitch_Gyro;
	Gimbal_Info.Feedback.Motors_Online = DM_Yaw_Motor.Data.Initlized && DM_Pitch_Motor.Data.Initlized;

	/* 未初始化或失能时清除串级PID与SMC 输出零力矩 */
	if((Gimbal_Info.Initialized == false) || (Command == NULL) || (Command->Enabled == false))
	{
		Gimbal_Info.Yaw_Cascade.Cascade_PID_Calc_Clear(&Gimbal_Info.Yaw_Cascade);
		Gimbal_Info.Pitch_Cascade.Cascade_PID_Calc_Clear(&Gimbal_Info.Pitch_Cascade);
		SMC_Reset(&Gimbal_Info.Yaw_SMC_Ctl);

		Gimbal_Info.Output.Torque_Yaw   = 0.f;
		Gimbal_Info.Output.Torque_Pitch = 0.f;
		Pitch_Follow_Gyro_LPF = 0.f;
		Yaw_Gyro_SMC_LPF = 0.f;
		return;
	}

	/* 偏航轴: SMC滑模闭环 目标角来自指令 反馈为IMU连续总角+低通陀螺仪Gyro[2]
	   低通抑制原始噪声引起的1kHz力矩抖动 截止约57Hz 保住阻尼响应速度 */
	Yaw_Gyro_SMC_LPF += YAW_GYRO_LPF_ALPHA * (Gimbal_Info.Feedback.Yaw_Gyro - Yaw_Gyro_SMC_LPF);

	Gimbal_Info.Yaw_SMC_Ctl.target = Command->Yaw_Target;
	SMC_Tick(&Gimbal_Info.Yaw_SMC_Ctl,
	         Gimbal_Info.Feedback.Yaw_Angle,
	         Yaw_Gyro_SMC_LPF);
	Gimbal_Info.Output.Torque_Yaw = Gimbal_Info.Yaw_SMC_Ctl.u;

	/* 俯仰轴: 串级闭环 角度环->角速度环 目标角来自指令 反馈为IMU姿态
	   陀螺仪野值限幅抑制SPI毛刺 低通仅作调试观测 不参与闭环 */
	float Gyro_Raw = Gimbal_Info.Feedback.Pitch_Gyro;
	if(Gyro_Raw > PITCH_GYRO_VALID_LIMIT)
	{
		Gyro_Raw = PITCH_GYRO_VALID_LIMIT;
	}
	else if(Gyro_Raw < -PITCH_GYRO_VALID_LIMIT)
	{
		Gyro_Raw = -PITCH_GYRO_VALID_LIMIT;
	}
	Pitch_Follow_Gyro_LPF += PITCH_FOLLOW_LPF_ALPHA * (Gyro_Raw - Pitch_Follow_Gyro_LPF);

	/* 重力前馈已关闭 需要时恢复下面两行 */
	// Gimbal_Info.Pitch_Cascade.Speed_PID.Feedforward =
	// 	Gimbal_Info.Config.Pitch_Gravity_Torque * cosf(Gimbal_Info.Feedback.Pitch_Angle * DegreesToRadians);
	Gimbal_Info.Pitch_Cascade.Speed_PID.Feedforward = 0.0f;

	Gimbal_Info.Output.Torque_Pitch = Cascade_PID_Calculate(&Gimbal_Info.Pitch_Cascade,
		Command->Pitch_Target, Gimbal_Info.Feedback.Pitch_Angle, Gyro_Raw);

	/* 输出力矩限幅 */
	if(Gimbal_Info.Output.Torque_Yaw > Gimbal_Info.Config.Yaw_Torque_Limit)
	{
		Gimbal_Info.Output.Torque_Yaw = Gimbal_Info.Config.Yaw_Torque_Limit;
	}
	else if(Gimbal_Info.Output.Torque_Yaw < -Gimbal_Info.Config.Yaw_Torque_Limit)
	{
		Gimbal_Info.Output.Torque_Yaw = -Gimbal_Info.Config.Yaw_Torque_Limit;
	}

	if(Gimbal_Info.Output.Torque_Pitch > Gimbal_Info.Config.Pitch_Torque_Limit)
	{
		Gimbal_Info.Output.Torque_Pitch = Gimbal_Info.Config.Pitch_Torque_Limit;
	}
	else if(Gimbal_Info.Output.Torque_Pitch < -Gimbal_Info.Config.Pitch_Torque_Limit)
	{
		Gimbal_Info.Output.Torque_Pitch = -Gimbal_Info.Config.Pitch_Torque_Limit;
	}
}
//------------------------------------------------------------------------------

/**
  * @brief  读取最近一次云台反馈.
  */
const Gimbal_Feedback_Typedef *Gimbal_Get_Feedback(void)
{
	return Gimbal_Info.Initialized ? &Gimbal_Info.Feedback : NULL;
}
//------------------------------------------------------------------------------
