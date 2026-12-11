/**
  ******************************************************************************
  * @file           : Control_Task.c
  * @brief          : 云台应用层控制任务
  * @note           : 参照 RoboNava_ECF 的 app 分层思路：
  *                   app_command(遥控->指令) -> app_gimbal/app_shooter(指令->力矩/电流)
  *                   CAN_Task 负责把 app 输出打包发送至电机。
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "Control_Task.h"
#include "cmsis_os.h"
#include "bsp_uart.h"
#include "app_command/app_command.h"
#include "app_gimbal/app_gimbal.h"
#include "app_shooter/app_shooter.h"
#include "led.hpp"
#include "Ix6_Remote.h"
#include "bsp_log.h"
#include "INS_Task.h"
#include "bmi088.h"
#include "Motor.h"
#include "fdcan.h"

/* Private define ------------------------------------------------------------*/
/**
 * @brief 控制周期 [s] 任务以 1kHz 运行.
 */
#define CONTROL_PERIOD  0.001f

/**
 * @brief 调试打印周期 [周期数] 1kHz任务下每100周期(100ms)打印一次.
 */
#define RC_PRINT_DIVIDER  100U

/* Private variables ---------------------------------------------------------*/
/**
 * @brief 命令模块配置
 *        通道量程660 偏航300deg/s 俯仰200deg/s
 *        俯仰限位[-30,40]deg 摩擦轮4000rpm.
 */
static Command_Config_Typedef Command_Config = {
	.Channel_Maximum_Offset        = 660.f,
	.Channel_Deadband              = 20.f,
	.Maximum_Yaw_Speed             = 300.f,
	.Maximum_Pitch_Speed           = 80.f,
	.Minimum_Pitch_Angle           = -30.f,
	.Maximum_Pitch_Angle           = 40.f,
	.Friction_Wheel_Speed_RPM      = 3500.f,
};

/**
 * @brief 云台模块配置 PID参数格式: KP KI KD Alpha Deadband I_MAX Output_MAX
 *        外环 Output_MAX 即最大角速度 [deg/s] 内环输出为 J4310 力矩 [N.m]
 *        @note 参数为经验初值 需结合机械实际整定.
 */
static Gimbal_Config_Typedef Gimbal_Config = {
	.Yaw_AngleParam     = {10.f,   0.f,   0.2f, 0.3f, 0.f, 0.f,    400.f},
	.Yaw_SpeedParam     = {0.02f,  0.01f, 0.f,  0.f,  0.f, 3.5f,   7.f},
	.Pitch_AngleParam   = {0.5f,  0.f,   0.02f, 0.3f, 0.f, 0.f,    50.f},
	.Pitch_SpeedParam   = {0.02f, 0.003f, 0.001f, 0.5f, 0.f, 1.0f,  5.f},
	.Yaw_Torque_Limit   = 7.f,
	.Pitch_Torque_Limit = 7.f,

	.Pitch_Gravity_Torque = 0.05f,
	.Pitch_Gyro_Follow_K  = 0.02f, /* 单环速度环KP: 目标0 反馈陀螺仪 手转30deg/s约阻0.6N.m */

	/* 偏航SMC参数: 跟随模式下 error≈ω*dt(1kHz) u≈-J*(C+K)*ω 为阻尼力矩
	   SMC速度反馈用低通后陀螺仪(app_gimbal内 约57Hz截止)
	   error_eps取小配合低通避免死区进出跳变(粘滑感)
	   epsilon取小抑制滑模面过零抖振
	   u_max首次上电1.5N.m验证方向 确认后放开到7 */
	.Yaw_SMC = {
		.C = 2.0f,          /* 滑模面系数 */
		.K = 5.0f,          /* 趋近律增益 */
		.error_eps = 0.001f,/* 误差死区[deg] 对应约1deg/s手速阈值 */
		.q = 21.0f,         /* 终端滑模幂次分子 */
		.p = 27.0f,         /* 终端滑模幂次分母 */
		.u_max = 1.5f,      /* 输出力矩限幅[N.m] */
		.J = 0.005f,        /* 等效转动惯量(整体增益缩放) */
		.epsilon = 0.2f,    /* 趋近律切换增益 */
	},
};

/**
 * @brief 发射机构配置 摩擦轮速度环 输入rpm 输出电流指令(0~16384).
 */
static Shooter_Config_Typedef Shooter_Config = {
	.Friction_SpeedParam    = {20.f, 0.8f, 0.f, 0.f, 0.f, 3000.f, 8000.f},
	.Friction_Current_Limit = 8000,
};

/* Private function prototypes ------------------------------------------------*/
static void Control_Init(void);

/**
  * @brief Function implementing the Start_Control_Task thread.
  * @param argument: Not used
  * @retval None
  */
void Control_Task(void const * argument)
{
  uint16_t RC_Print_Cnt = 0;

  Control_Init();

  /* Infinite loop */
  for(;;)
  {
    /* 任务存活打卡 */
    LED_TaskKick(LED_TASK_CONTROL);

    /* 遥控输入 -> 云台/发射指令 使能瞬间目标角跟随当前姿态 */
    Command_Update(CONTROL_PERIOD, Gimbal_Get_Feedback());

    /* 云台指令 -> 双轴串级PID -> 输出力矩 */
    Gimbal_Update(&Command_Info.Output.Gimbal);

    /* 发射指令 -> 摩擦轮速度环 -> 输出电流 */
    Shooter_Update(&Command_Info.Output.Shooter);

    /* RTT 波形输出(1kHz 8通道): 偏航SMC滑模闭环整定曲线
     * ch0=目标角[deg] ch1=当前角[deg] ch2=误差[deg]
     * ch3=低通陀螺仪角速度[deg/s] ch4=输出力矩指令[N.m] ch5=滑模面s
     * ch6=电机反馈力矩[N.m] ch7=电机转子速度[rad/s] */
    bsp_log_plot(0U, Command_Info.Output.Gimbal.Yaw_Target);
    bsp_log_plot(1U, Gimbal_Info.Feedback.Yaw_Angle);
    bsp_log_plot(2U, Gimbal_Info.Yaw_SMC_Ctl.error);
    bsp_log_plot(3U, Yaw_Gyro_SMC_LPF);
    bsp_log_plot(4U, Gimbal_Info.Output.Torque_Yaw);
    bsp_log_plot(5U, Gimbal_Info.Yaw_SMC_Ctl.s);
    bsp_log_plot(6U, DM_Yaw_Motor.Data.Torque);
    bsp_log_plot(7U, DM_Yaw_Motor.Data.Velocity);

    /* RTT 调试输出: 每100ms打印一次
     * 偏航SMC调参行字段与波形通道对应 见下方YAW行注释 */
    if(++RC_Print_Cnt >= RC_PRINT_DIVIDER)
    {
      RC_Print_Cnt = 0;

      /* ---- 以下为闭环整定日志 注释保留 需要时恢复 ----
      (void)bsp_log_printf("PIT on:%d tgt:%.2f ang:%.2f spdSet:%.2f gyro:%.2f tq:%.2f mtq:%.2f ff:%.2f mvel:%.2f\r\n",
                           Command_Info.Output.Online,
                           Command_Info.Output.Gimbal.Pitch_Target,
                           Gimbal_Info.Feedback.Pitch_Angle,
                           Gimbal_Info.Pitch_Cascade.Speed_Setpoint,
                           Gimbal_Info.Feedback.Pitch_Gyro,
                           Gimbal_Info.Output.Torque_Pitch,
                           DM_Pitch_Motor.Data.Torque,
                           Gimbal_Info.Pitch_Cascade.Speed_PID.Feedforward,
                           DM_Pitch_Motor.Data.Velocity);

      (void)bsp_log_printf("GRAV ang:%.2f ff:%.2f\r\n",
                           Gimbal_Info.Feedback.Pitch_Angle,
                           Gimbal_Info.Pitch_Cascade.Speed_PID.Feedforward);

      (void)bsp_log_printf("FW en:%d m1:%d m2:%d\r\n",
                           Command_Info.Output.Shooter.Friction_Enabled,
                           Friction_Wheel_Motor[0].Data.Initlized,
                           Friction_Wheel_Motor[1].Data.Initlized);

      ---- 闭环整定日志注释结束 ---- */

      /* 偏航SMC调参: tgt=目标角[deg] ang=当前角[deg连续角] err=误差[deg]
       * gyro=低通陀螺仪[deg/s] u=输出力矩[N.m] s=滑模面 */
      (void)bsp_log_printf("YAW tgt:%.2f ang:%.2f err:%.2f gyro:%.2f u:%.2f s:%.3f\r\n",
                           Command_Info.Output.Gimbal.Yaw_Target,
                           Gimbal_Info.Feedback.Yaw_Angle,
                           Gimbal_Info.Yaw_SMC_Ctl.error,
                           Yaw_Gyro_SMC_LPF,
                           Gimbal_Info.Yaw_SMC_Ctl.u,
                           Gimbal_Info.Yaw_SMC_Ctl.s);

      /* ---- 以下为陀螺仪通道核对日志 注释保留 需要时恢复 ----
      (void)bsp_log_printf("GYRO g0:%.2f g1:%.2f g2:%.2f\r\n",
                           INS_Info.Gyro[0] * 57.295779513f,
                           INS_Info.Gyro[1] * 57.295779513f,
                           INS_Info.Gyro[2] * 57.295779513f);
      ---- 陀螺仪通道核对日志注释结束 ---- */

      /* ---- 以下为陀螺仪测试日志 注释保留 需要时恢复 ----
      (void)bsp_log_printf("FOLLOW on:%d gy:%.2f lp:%.2f tq:%.2f mtq:%.2f mvel:%.2f ang:%.2f\r\n",
                           Command_Info.Output.Online,
                           Gimbal_Info.Feedback.Pitch_Gyro,
                           Pitch_Follow_Gyro_LPF,
                           Gimbal_Info.Output.Torque_Pitch,
                           DM_Pitch_Motor.Data.Torque,
                           DM_Pitch_Motor.Data.Velocity,
                           Gimbal_Info.Feedback.Pitch_Angle);

      (void)bsp_log_printf("GYRO pit:%.2f yaw:%.2f rol:%.2f\r\n",
                           INS_Info.Pitch_Gyro,
                           INS_Info.Yaw_Gyro,
                           INS_Info.Roll_Gyro);

      ---- 陀螺仪测试日志注释结束 ---- */

      /* ---- 以下为闭环整定日志 注释保留 恢复串级闭环时启用 ----
      (void)bsp_log_printf("RC on:%d | FW1 on:%d vel:%d cur:%d tmp:%d | FW2 on:%d vel:%d cur:%d tmp:%d\r\n",
                           Command_Info.Output.Online,
                           Friction_Wheel_Motor[0].Data.Initlized,
                           Friction_Wheel_Motor[0].Data.Velocity,
                           Friction_Wheel_Motor[0].Data.Current,
                           Friction_Wheel_Motor[0].Data.Temperature,
                           Friction_Wheel_Motor[1].Data.Initlized,
                           Friction_Wheel_Motor[1].Data.Velocity,
                           Friction_Wheel_Motor[1].Data.Current,
                           Friction_Wheel_Motor[1].Data.Temperature);

      (void)bsp_log_printf("PIT tgt:%.2f ang:%.2f gyro:%.2f spdSet:%.2f tq:%.2f ff:%.2f en:%d mos:%d rot:%d\r\n",
                           Command_Info.Pitch_Target,
                           Gimbal_Info.Feedback.Pitch_Angle,
                           Gimbal_Info.Feedback.Pitch_Gyro,
                           Gimbal_Info.Pitch_Cascade.Speed_Setpoint,
                           Gimbal_Info.Output.Torque_Pitch,
                           Gimbal_Info.Pitch_Cascade.Speed_PID.Feedforward,
                           DM_Pitch_Motor.Data.State,
                           (int)DM_Pitch_Motor.Data.Temperature_MOS,
                           (int)DM_Pitch_Motor.Data.Temperature_Rotor);

      (void)bsp_log_printf("SH en:%d swA:%d swB:%d swD:%d\r\n",
                           Command_Info.Output.Shooter.Friction_Enabled,
                           i6x_ctrl.s[I6X_SW_A],
                           i6x_ctrl.s[I6X_SW_B],
                           i6x_ctrl.s[I6X_SW_D]);
      ---- 闭环整定日志注释结束 ---- */
    }

    osDelay(1);
  }
}

/**
  * @brief  控制任务初始化 依次初始化命令/云台/发射机构应用模块.
  */
static void Control_Init(void)
{
  Command_Init(&Command_Config);

  Gimbal_Init(&Gimbal_Config);

  Shooter_Init(&Shooter_Config);
}
