/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : app_command.h
  * @brief          : 命令应用模块接口 -- 遥控输入到云台/发射命令的转换
  * @note           : 参照 RoboNava_ECF 的 app_command 思路：把与设备无关的遥控
  *                   输入归一化后按通道速率累积云台目标角，生成云台/发射命令，
  *                   不依赖具体的遥控设备与视觉模块。
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef APP_COMMAND_H
#define APP_COMMAND_H

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"
#include "stdbool.h"
#include "app_gimbal/app_gimbal.h"
#include "app_shooter/app_shooter.h"

/* Exported types ------------------------------------------------------------*/

/**
 * @brief 命令模块的静态配置。
 */
typedef struct
{
	float Channel_Maximum_Offset;       /*!< 遥控通道量程（减中值后的最大值），典型 660 */
	float Channel_Deadband;             /*!< 遥控通道死区 [原始通道值] 摇杆回中误差补偿 典型 20 */
	float Maximum_Yaw_Speed;            /*!< 偏航目标角速率上限 [deg/s] */
	float Maximum_Pitch_Speed;          /*!< 俯仰目标角速率上限 [deg/s] */
	float Minimum_Pitch_Angle;          /*!< 俯仰目标角下限 [deg] */
	float Maximum_Pitch_Angle;          /*!< 俯仰目标角上限 [deg] */
	float Friction_Wheel_Speed_RPM;     /*!< 摩擦轮目标转速 [rpm] */
}Command_Config_Typedef;

/**
 * @brief 命令模块每周期发布的输出指令。
 */
typedef struct
{
	Gimbal_Command_Typedef Gimbal;    /*!< 云台运动指令 */
	Shooter_Command_Typedef Shooter;  /*!< 发射机构指令 */
	bool Online;                      /*!< 遥控在线标志 */
}Command_Output_Typedef;

/**
 * @brief 命令模块运行时实例。
 */
typedef struct
{
	Command_Config_Typedef Config;    /*!< 静态配置的副本 */
	Command_Output_Typedef Output;    /*!< 最近一次发布的输出指令 */
	float Yaw_Target;                 /*!< 累积的偏航目标角 [deg] */
	float Pitch_Target;               /*!< 累积的俯仰目标角 [deg] */
	uint32_t Last_Frame_Cnt;          /*!< 上一周期遥控合法帧计数 用于失联检测 */
	uint16_t Lost_Count;              /*!< 连续无新帧周期计数 */
	bool Last_Online;                 /*!< 上一周期遥控在线标志 用于检测使能上升沿 */
	bool Initialized;                 /*!< 初始化完成标志 */
}Command_Info_Typedef;

/* Exported variables ---------------------------------------------------------*/
/**
 * @brief 命令模块运行时实例。
 */
extern Command_Info_Typedef Command_Info;

/* Exported functions prototypes ---------------------------------------------*/
/**
 * @brief 初始化命令模块（拷贝静态配置）。
 */
extern void Command_Init(const Command_Config_Typedef *Config);

/**
 * @brief 执行一个命令转换周期 读取遥控输入并发布云台/发射指令.
 * @param Delta_Time 距上次调用的经过时间 [s].
 * @param Gimbal_Feedback 云台反馈 用于使能瞬间目标角跟随当前姿态.
 */
extern void Command_Update(float Delta_Time,const Gimbal_Feedback_Typedef *Gimbal_Feedback);

/**
 * @brief 读取最近一次发布的输出指令.
 */
extern const Command_Output_Typedef *Command_Get_Output(void);

#endif //APP_COMMAND_H
