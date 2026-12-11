/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : pid.c
  * @brief          : pid functions 
  * @author         : Yan Yuanbin
  * @date           : 2023/04/27
  * @version        : v1.0
  ******************************************************************************
  * @attention      : To be perfected
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef CONTROLLER_PID_H
#define CONTROLLER_PID_H

/* Includes ------------------------------------------------------------------*/
#include "config.h"
#include "lpf.h"
#include <stdbool.h>
/* Exported defines -----------------------------------------------------------*/
/**
 * @brief macro definition of the VAL_LIMIT that restricts the value of the specified variable.
 * @param x: the specified variable
 * @param min: the minimum value of the specified variable
 * @param max: the maximum value of the specified variable
 * @retval none
 */
#define VAL_LIMIT(x,min,max)  do{ \
                                    if ((x) > (max)) {(x) = (max);} \
                                    else if ((x) < (min)) {(x) = (min);} \
                                }while(0U)

/**
 * @brief macro definition of the number of pid parameters
*/
#ifndef PID_PARAMETER_NUM 
#define PID_PARAMETER_NUM 7							
#endif

/* Exported types ------------------------------------------------------------*/
/**
 * @brief typedef enum that contains the Error status for the pid controller.
 */
typedef enum
{
    PID_ERROR_NONE = 0x00U,        /*!< No error */
    PID_FAILED_INIT = 0x01U,        /*!< Initialization failed */
		PID_CALC_NANINF = 0x02U,      /*!< Not-a-number (NaN) or infinity is generated */
    PID_Status_NUM,
}PID_Status_e;

/**
 * @brief typedef enum that contains the type for the pid controller.
 */
typedef enum
{
		PID_Type_None = 0x00U,         /*!< No Type */
		PID_POSITION = 0x01U,          /*!< position pid */
		PID_VELOCITY = 0x02U,          /*!< velocity pid */
    PID_TYPE_NUM,
}PID_Type_e;

/**
 * @brief typedef structure that contains the information for the pid Error handler.
 */
typedef struct
{
    uint16_t ErrorCount;    /*!< Error status judgment count */
    PID_Status_e Status;    /*!< Error Status */
}PID_ErrorHandler_Typedef;

/**
 * @brief typedef structure that contains the parameters for the pid controller.
 */
typedef struct
{
    float KP;             //比例系数
    float KI;             //积分系数
    float KD;             //微分系数
    float Alpha;           //微分一阶滤波器系数
		float Deadband;       //死区 当误差绝对值小于死区 PID停止计算。
    float LimitIntegral;  //积分限幅
    float LimitOutput;    //总输出限幅
}PID_Parameter_Typedef;

/**
 * @brief typedef structure that contains the information for the pid controller.
 */
typedef struct _PID_TypeDef
{
		PID_Type_e Type;    //PID类型 位置式or增量式 通常使用位置式
	
		float Target;       //目标值
		float Measure;      //实际值
	
    float Err[3];       //误差 目标值-期望值 = 误差 当前以及过去两次的误差 
		float Integral;     //误差积分值 误差累加
    float Pout;         // KP * 误差值 比例输出
    float Iout;         // KI * 误差积分 积分输出
    float Dout;         // KD * 误差微分（差分）微分输出
    float Output;       //总输出 Pout + Iout + Dout + Feedforward = Output

    float Feedforward;  //前馈分量（仅位置式生效） 重力补偿/目标速度前馈等 在计算前直接对该成员赋值
    bool Derivative_On_Measurement; //微分先行 true=微分作用于测量值（默认，避免目标值突变引起微分冲击） false=微分作用于误差
    float Prev_Measure; //上一周期测量值 用于微分先行
    bool First_Calc;    //首次计算标志 用于初始化测量值历史
		
	  LowPassFilter1p_Info_TypeDef Dout_LPF; //微分输出的一阶滤波器
	
	
		PID_Parameter_Typedef Param;            //PID参数结构体
    PID_ErrorHandler_Typedef ERRORHandler;  //PID错误处理结构体

    /**
     * @brief 初始化PID参数的函数指针，将PID参数装载至PID参数结构体中。
     * @param PID: 指向_pid_TypeDef结构的指针，包含PID控制器的信息。
     * @param Param: 指向PID参数的浮点型指针，包含PID参数。
     * @retval PID错误状态 返回PID是否初始化成功。
     */
    PID_Status_e (*PID_Param_Init)(struct _PID_TypeDef *PID,float *Param);

    /**
     * @brief 清除pid计算函数的简短指针。
     * @param PID:指向_pid_TypeDef结构的指针，包含PID控制器的信息。
     * @retval 无.
     */
		void (*PID_Calc_Clear)(struct _PID_TypeDef *PID);
				
}PID_Info_TypeDef;


/* Exported functions prototypes ---------------------------------------------*/
/**
 * @brief Initializes the PID Controller.
 */
extern void PID_Init(PID_Info_TypeDef *Pid,PID_Type_e type,float para[PID_PARAMETER_NUM]);
/**
  * @brief  Caculate the PID Controller
  */
extern float PID_Calculate(PID_Info_TypeDef *PID, float Target,float Measure);

/**
 * @brief typedef structure that contains the information for the cascade pid controller.
 * @note  参照 ECF 串级思路：外环（角度环）输出限幅后作为内环（角速度环）目标。
 *        角度环的 LimitOutput 即云台最大角速度限幅。
 */
typedef struct _Cascade_PID_TypeDef
{
    PID_Info_TypeDef Angle_PID;   //外环 角度环 输出为期望角速度 其LimitOutput即最大角速度
    PID_Info_TypeDef Speed_PID;   //内环 角速度环 前馈可直接对Speed_PID.Feedforward赋值

    float Speed_Setpoint;         //速度环目标值（外环输出） 用于调试观察

    /**
     * @brief 清除串级PID计算值的函数指针。
     */
    void (*Cascade_PID_Calc_Clear)(struct _Cascade_PID_TypeDef *Cascade);
}Cascade_PID_Info_TypeDef;

/**
 * @brief 初始化串级PID控制器（角度环 + 角速度环 均为位置式）.
 * @Param Cascade: 指向Cascade_PID_Info_TypeDef结构的指针.
 * @Param AngleParam: 角度环参数数组 kp ki kd alpha deadband I_MAX Output_MAX(即最大角速度).
 * @Param SpeedParam: 角速度环参数数组.
 */
extern void Cascade_PID_Init(Cascade_PID_Info_TypeDef *Cascade,float AngleParam[PID_PARAMETER_NUM],float SpeedParam[PID_PARAMETER_NUM]);

/**
  * @brief  串级PID控制器计算函数 外环输出限幅后作为内环目标.
  * @Param  Cascade 指向Cascade_PID_Info_TypeDef结构的指针.
  * @Param  Angle_Target 目标角度.
  * @Param  Angle_Measure 测量角度（建议使用连续角度）.
  * @Param  Speed_Measure 测量角速度（陀螺仪）.
  * @retval 串级PID总输出（电流/电压指令）.
  */
extern float Cascade_PID_Calculate(Cascade_PID_Info_TypeDef *Cascade, float Angle_Target,float Angle_Measure,float Speed_Measure);

#endif //CONTROLLER_PID_H


