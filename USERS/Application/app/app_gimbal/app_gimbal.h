/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : app_gimbal.h
  * @brief          : 云台应用模块接口 -- 偏航/俯仰双轴控制
  * @note           : 参照 RoboNava_ECF 的 app_gimbal 思路：以 IMU 姿态为反馈，
  *                   通过角度环->角速度环串级 PID 输出达妙 J4310 的 MIT 力矩，
  *                   init/update/get_feedback 实例化模式，指令与反馈解耦。
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef APP_GIMBAL_H
#define APP_GIMBAL_H

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"
#include "stdbool.h"
#include "PID.h"
#include "slidingmodec.h"

/* Exported types ------------------------------------------------------------*/
/**
 * @brief 云台模块的静态配置（PID 参数数组格式: KP KI KD Alpha Deadband I_MAX Output_MAX）。
 */
typedef struct
{
	float Yaw_AngleParam[PID_PARAMETER_NUM];     /*!< 偏航角度环参数 Output_MAX 即最大角速度 [deg/s] */
	float Yaw_SpeedParam[PID_PARAMETER_NUM];     /*!< 偏航角速度环参数 输出为力矩 [N.m] */
	float Pitch_AngleParam[PID_PARAMETER_NUM];   /*!< 俯仰角度环参数 */
	float Pitch_SpeedParam[PID_PARAMETER_NUM];   /*!< 俯仰角速度环参数 */
	float Yaw_Torque_Limit;                      /*!< 偏航输出力矩限幅 [N.m] 通常取 J4310 T_MAX */
	float Pitch_Torque_Limit;                    /*!< 俯仰输出力矩限幅 [N.m] */
	float Pitch_Gravity_Torque;                  /*!< 俯仰重力补偿系数 水平时输出力矩 [N.m 带符号]
	                                                  实际前馈 = 系数*cos(俯仰角) 抬头为正则取正值 */
	float Pitch_Gyro_Follow_K;                   /*!< 俯仰单环速度环KP 目标速度0 反馈陀螺仪 力矩 = -K*角速度 [N.m/(deg/s)]
	                                                  手转受阻=方向一致 自发加速=方向相反 即串级闭环的内环 */
	struct
	{
		float C;            /*!< 滑模面系数 */
		float K;            /*!< 滑模面趋近律增益 */
		float error_eps;    /*!< 误差死区 [deg] |e|小于该值输出0 */
		float q;            /*!< 终端滑模幂次分子 */
		float p;            /*!< 终端滑模幂次分母 */
		float u_max;        /*!< 输出力矩限幅 [N.m] */
		float J;            /*!< 等效转动惯量(整体增益缩放) */
		float epsilon;      /*!< 趋近律切换增益 */
	}Yaw_SMC;               /*!< 偏航SMC滑模控制参数 */
}Gimbal_Config_Typedef;

/**
 * @brief 云台运动指令（由 app_command 发布）。
 */
typedef struct
{
	bool Enabled;          /*!< 云台使能 */
	float Yaw_Target;      /*!< 偏航目标角 [deg 连续角] */
	float Pitch_Target;    /*!< 俯仰目标角 [deg] */
}Gimbal_Command_Typedef;

/**
 * @brief 云台反馈。
 */
typedef struct
{
	float Yaw_Angle;       /*!< 偏航测量角 [deg IMU 连续角] */
	float Pitch_Angle;     /*!< 俯仰测量角 [deg IMU] */
	float Yaw_Gyro;        /*!< 偏航角速度 [deg/s 陀螺仪] */
	float Pitch_Gyro;      /*!< 俯仰角速度 [deg/s 陀螺仪] */
	bool Motors_Online;    /*!< 双轴电机在线 */
}Gimbal_Feedback_Typedef;

/**
 * @brief 云台运行时实例。
 */
typedef struct
{
	Gimbal_Config_Typedef Config;       /*!< 静态配置的副本 */
	Cascade_PID_Info_TypeDef Yaw_Cascade;    /*!< 偏航串级PID 角度环->角速度环(保留 闭环已换SMC) */
	Cascade_PID_Info_TypeDef Pitch_Cascade;  /*!< 俯仰串级PID 角度环->角速度环 */
	SMC Yaw_SMC_Ctl;                    /*!< 偏航SMC滑模控制器实例 */
	Gimbal_Feedback_Typedef Feedback;   /*!< 最近一次云台反馈 */
	struct
	{
		float Torque_Yaw;    /*!< 偏航输出力矩 [N.m] 由 CAN 任务发送至 DM_Yaw_Motor */
		float Torque_Pitch;  /*!< 俯仰输出力矩 [N.m] 由 CAN 任务发送至 DM_Pitch_Motor */
	}Output;
	bool Initialized;                   /*!< 初始化完成标志 */
}Gimbal_Info_Typedef;

/* Exported variables ---------------------------------------------------------*/
/**
 * @brief 云台运行时实例。
 */
extern Gimbal_Info_Typedef Gimbal_Info;

/**
 * @brief 俯仰跟随测试: 低通后角速度 [deg/s] 力矩驱动源 调试观测用.
 */
extern float Pitch_Follow_Gyro_LPF;

/**
 * @brief 偏航SMC用低通后角速度 [deg/s] 调试观测用.
 */
extern float Yaw_Gyro_SMC_LPF;

/* Exported functions prototypes ---------------------------------------------*/
/**
 * @brief 初始化云台模块（拷贝配置并初始化双轴串级PID）。
 */
extern void Gimbal_Init(const Gimbal_Config_Typedef *Config);

/**
 * @brief 执行一个云台控制周期 以IMU姿态为反馈计算双轴输出力矩.
 * @param Command 云台运动指令（app_command 发布）.
 */
extern void Gimbal_Update(const Gimbal_Command_Typedef *Command);

/**
 * @brief 读取最近一次云台反馈.
 */
extern const Gimbal_Feedback_Typedef *Gimbal_Get_Feedback(void);

#endif //APP_GIMBAL_H
