/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : app_shooter.h
  * @brief          : 发射机构应用模块接口 -- 摩擦轮控制
  * @note           : 参照 RoboNava_ECF 的 app_shooter 思路：双摩擦轮速度环控制，
  *                   init/update/get_feedback 实例化模式，指令与反馈解耦。
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef APP_SHOOTER_H
#define APP_SHOOTER_H

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"
#include "stdbool.h"
#include "PID.h"

/* Exported types ------------------------------------------------------------*/
/**
 * @brief 发射机构模块的静态配置。
 */
typedef struct
{
	float Friction_SpeedParam[PID_PARAMETER_NUM];  /*!< 摩擦轮速度环参数 输入rpm 输出电流指令 */
	int16_t Friction_Current_Limit;                /*!< 摩擦轮输出电流限幅 (0~16384) */
}Shooter_Config_Typedef;

/**
 * @brief 发射机构运动指令（由 app_command 发布）。
 */
typedef struct
{
	bool Friction_Enabled;       /*!< 摩擦轮使能 */
	float Friction_Speed_RPM;    /*!< 摩擦轮目标转速 [rpm] */
}Shooter_Command_Typedef;

/**
 * @brief 发射机构反馈。
 */
typedef struct
{
	float Wheel_Velocity[2];     /*!< 双摩擦轮测量转速 [rpm] */
	bool Motors_Online;          /*!< 摩擦轮电机在线 */
}Shooter_Feedback_Typedef;

/**
 * @brief 发射机构运行时实例。
 */
typedef struct
{
	Shooter_Config_Typedef Config;             /*!< 静态配置的副本 */
	PID_Info_TypeDef Friction_PID[2];          /*!< 双摩擦轮速度环 */
	Shooter_Feedback_Typedef Feedback;         /*!< 最近一次发射机构反馈 */
	struct
	{
		int16_t Current[2];                    /*!< 双摩擦轮电流指令 由 CAN 任务发送 */
	}Output;
	bool Initialized;                          /*!< 初始化完成标志 */
}Shooter_Info_Typedef;

/* Exported variables ---------------------------------------------------------*/
/**
 * @brief 发射机构运行时实例。
 */
extern Shooter_Info_Typedef Shooter_Info;

/* Exported functions prototypes ---------------------------------------------*/
/**
 * @brief 初始化发射机构模块（拷贝配置并初始化摩擦轮速度环）。
 */
extern void Shooter_Init(const Shooter_Config_Typedef *Config);

/**
 * @brief 执行一个发射机构控制周期 计算双摩擦轮电流指令.
 * @param Command 发射机构指令（app_command 发布）.
 */
extern void Shooter_Update(const Shooter_Command_Typedef *Command);

/**
 * @brief 读取最近一次发射机构反馈.
 */
extern const Shooter_Feedback_Typedef *Shooter_Get_Feedback(void);

#endif //APP_SHOOTER_H
