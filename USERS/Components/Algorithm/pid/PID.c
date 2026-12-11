/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : PID.c
  * @brief          : PID functions 
  * @author         : GrassFan Wang
  * @date           : 2024/12/29
  * @version        : v1.1
  ******************************************************************************
  * @attention      : To be perfected
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "PID.h"
/* Includes ------------------------------------------------------------------*/

/**
 * @brief 初始化PID参数.
 * @Param PID: 指向PID_Info_TypeDef结构的指针，包含PID控制器的信息.
 * @Param Param: 指向PID参数的浮点数指针，包含PID参数信息.
 * @retval PID错误状态.
 */
static PID_Status_e PID_Param_Init(PID_Info_TypeDef *PID,float Param[PID_PARAMETER_NUM])
{
    //判断PID类型和参数是否为空 若为空 返回PID_FAILED_INIT（初始化失败）
    if(PID->Type == PID_Type_None || Param == NULL)
    {
      return PID_FAILED_INIT;
    }
    
    //初始化PID参数
    PID->Param.KP = Param[0];
    PID->Param.KI = Param[1];
    PID->Param.KD = Param[2];
    PID->Param.Alpha = Param[3];
    if( PID->Param.Alpha > 0.f &&  PID->Param.Alpha < 1.f) 
		LowPassFilter1p_Init(&PID->Dout_LPF,PID->Param.Alpha);
		
		PID->Param.Deadband = Param[4];
    PID->Param.LimitIntegral = Param[5];
    PID->Param.LimitOutput = Param[6];

    //微分先行默认开启 微分作用于测量值 避免目标值突变引起微分冲击 可在初始化后修改
    PID->Derivative_On_Measurement = true;

    //清除PID错误计数
    PID->ERRORHandler.ErrorCount = 0;

		//返回PID_ERROR_NONE（无错误状态）
    return PID_ERROR_NONE;
}
//------------------------------------------------------------------------------


/**
 * @brief 清除PID计算值，将所有输出赋0.
 * @Param PID: 指向PID_Info_TypeDef结构的指针，包含PID控制器的信息.
 * @retval 无.
 */
static void PID_Calc_Clear(PID_Info_TypeDef *PID)
{
	//将所有输出赋0
	memset(PID->Err,0,sizeof(PID->Err));
	PID->Integral = 0;
		
	PID->Pout = 0;
	PID->Iout = 0;
	PID->Dout = 0;
	PID->Output = 0;

	//清除前馈与测量值历史 置首次计算标志避免下一拍微分项冲击
	PID->Feedforward = 0;
	PID->Prev_Measure = 0;
	PID->First_Calc = true;
}
//------------------------------------------------------------------------------


/**
 * @brief 初始化PID控制器.
 * @Param PID: 指向PID_Info_TypeDef结构的指针，包含PID控制器的信息.
 * @Param Type: PID控制器类型.
 * @Param Param:指向PID参数的浮点数指针，包含PID参数信息.
 * @retval PID错误状态.
 */
void PID_Init(PID_Info_TypeDef *PID,PID_Type_e Type,float Param[PID_PARAMETER_NUM])
{
	
		PID->Type = Type;

		PID->PID_Calc_Clear = PID_Calc_Clear;
    PID->PID_Param_Init = PID_Param_Init;

		PID->PID_Calc_Clear(PID);
    PID->ERRORHandler.Status = PID->PID_Param_Init(PID, Param);
}
//------------------------------------------------------------------------------


/**
  * @brief 判断PID错误状态
  * @Param PID: 指向PID_Info_TypeDef结构的指针，包含PID控制器的信息.
  * @retval 无.
  */
static void PID_ErrorHandle(PID_Info_TypeDef *PID)
{
		/* Judge NAN/INF */
		if(isnan(PID->Output) == true || isinf(PID->Output)==true)
		{
				PID->ERRORHandler.Status = PID_CALC_NANINF;
		}
}
//------------------------------------------------------------------------------

/**
  * @brief  PID控制器计算函数
  * @Param  *PID pointer to a PID_TypeDef_t structure that contains
  *              the configuration information for the specified PID. 
  * @Param  Target  Target for the PID controller
  * @Param  Measure Measure for the PID controller
  * @retval the PID Output
  */
float PID_Calculate(PID_Info_TypeDef *PID, float Target,float Measure)
{		
  /* update the PID error status */
  PID_ErrorHandle(PID);
  if(PID->ERRORHandler.Status != PID_ERROR_NONE)
  {
    PID->PID_Calc_Clear(PID);
    return 0;
  }
  
  /* update the target/measure */
  PID->Target =  Target;
  PID->Measure = Measure;

  /* update the error */
	PID->Err[2] = PID->Err[1];
	PID->Err[1] = PID->Err[0];
	PID->Err[0] = PID->Target - PID->Measure;

  /* 首次计算时初始化测量值历史 避免微分先行首拍冲击 */
  if(PID->First_Calc)
  {
    PID->Prev_Measure = PID->Measure;
    PID->First_Calc = false;
  }
		
  if(fabsf(PID->Err[0]) >= PID->Param.Deadband)
  {
		/* update the PID controller output */
		if(PID->Type == PID_POSITION)
		{
      /* 更新积分项候选值 KI为0时清零积分 */
      float Integral_Candidate;
      float Output_Unsaturated;
      Integral_Candidate = (PID->Param.KI != 0.f) ? (PID->Integral + PID->Err[0]) : 0.f;
      VAL_LIMIT(Integral_Candidate,-PID->Param.LimitIntegral,PID->Param.LimitIntegral);

      /* Update the Proportional Output,Integral Output,Derivative Output */
      PID->Pout = PID->Param.KP * PID->Err[0];
      PID->Iout = PID->Param.KI * Integral_Candidate;
      /* 微分先行 默认作用于测量值 避免目标值突变的微分冲击 */
      if(PID->Derivative_On_Measurement)
        PID->Dout = PID->Param.KD * (PID->Prev_Measure - PID->Measure);
      else
        PID->Dout = PID->Param.KD * (PID->Err[0] - PID->Err[1]);
      if( PID->Param.Alpha > 0.f &&  PID->Param.Alpha < 1.f){
			
				 PID->Dout_LPF.Alpha = PID->Param.Alpha;
			   PID->Dout = LowPassFilter1p_Update(&PID->Dout_LPF, PID->Dout);
			
			}
      /* 前馈分量参与输出合成（仅位置式） 重力补偿/目标速度前馈等 */
      Output_Unsaturated = PID->Pout + PID->Iout + PID->Dout + PID->Feedforward;
      PID->Output = Output_Unsaturated;
      VAL_LIMIT(PID->Output,-PID->Param.LimitOutput,PID->Param.LimitOutput);

      /* 反饱和积分（conditional integration）
         输出已饱和 且 误差方向会加剧饱和时 冻结积分 回退至上一周期积分值 */
      if(((Output_Unsaturated >  PID->Param.LimitOutput) && (PID->Err[0] > 0.f)) ||
         ((Output_Unsaturated < -PID->Param.LimitOutput) && (PID->Err[0] < 0.f)))
      {
        Integral_Candidate = PID->Integral;
        PID->Iout = PID->Param.KI * Integral_Candidate;

        Output_Unsaturated = PID->Pout + PID->Iout + PID->Dout + PID->Feedforward;
        PID->Output = Output_Unsaturated;
        VAL_LIMIT(PID->Output,-PID->Param.LimitOutput,PID->Param.LimitOutput);
      }

      /* 提交积分项 */
      PID->Integral = Integral_Candidate;
		}
		else if(PID->Type == PID_VELOCITY)
		{
      /* Update the Proportional Output,Integral Output,Derivative Output */
      PID->Pout = PID->Param.KP * (PID->Err[0] - PID->Err[1]);
      PID->Iout = PID->Param.KI * (PID->Err[0]);
      PID->Dout = PID->Param.KD * (PID->Err[0] - 2.f*PID->Err[1] + PID->Err[2]);
      if( PID->Param.Alpha > 0.f &&  PID->Param.Alpha < 1.f){
			
				 PID->Dout_LPF.Alpha = PID->Param.Alpha;
			   PID->Dout = LowPassFilter1p_Update(&PID->Dout_LPF, PID->Dout);
			
			}
      /* update the PID output */
      PID->Output += PID->Pout + PID->Iout + PID->Dout;
      VAL_LIMIT(PID->Output,-PID->Param.LimitOutput,PID->Param.LimitOutput);
		}
  }

  /* 更新测量值历史 供下一周期微分先行使用 */
  PID->Prev_Measure = PID->Measure;

  return PID->Output;
}
//------------------------------------------------------------------------------


/**
  * @brief  清除串级PID计算值 同时清除外环与内环.
  * @Param  Cascade 指向Cascade_PID_Info_TypeDef结构的指针.
  * @retval 无.
  */
static void Cascade_PID_Calc_Clear(Cascade_PID_Info_TypeDef *Cascade)
{
	Cascade->Angle_PID.PID_Calc_Clear(&Cascade->Angle_PID);
	Cascade->Speed_PID.PID_Calc_Clear(&Cascade->Speed_PID);
	Cascade->Speed_Setpoint = 0.f;
}
//------------------------------------------------------------------------------


/**
  * @brief  初始化串级PID控制器 角度环+角速度环 均为位置式.
  * @Param  Cascade 指向Cascade_PID_Info_TypeDef结构的指针.
  * @Param  AngleParam 角度环参数数组 其Output_MAX即云台最大角速度限幅.
  * @Param  SpeedParam 角速度环参数数组.
  * @retval 无.
  */
void Cascade_PID_Init(Cascade_PID_Info_TypeDef *Cascade,float AngleParam[PID_PARAMETER_NUM],float SpeedParam[PID_PARAMETER_NUM])
{
	PID_Init(&Cascade->Angle_PID,PID_POSITION,AngleParam);
	PID_Init(&Cascade->Speed_PID,PID_POSITION,SpeedParam);

	Cascade->Cascade_PID_Calc_Clear = Cascade_PID_Calc_Clear;
	Cascade->Cascade_PID_Calc_Clear(Cascade);
}
//------------------------------------------------------------------------------


/**
  * @brief  串级PID控制器计算 外环（角度环）输出限幅后作为内环（角速度环）目标.
  * @Param  Cascade 指向Cascade_PID_Info_TypeDef结构的指针.
  * @Param  Angle_Target 目标角度.
  * @Param  Angle_Measure 测量角度（建议使用连续角度）.
  * @Param  Speed_Measure 测量角速度（陀螺仪）.
  * @retval 串级PID总输出（电流/电压指令）.
  */
float Cascade_PID_Calculate(Cascade_PID_Info_TypeDef *Cascade, float Angle_Target,float Angle_Measure,float Speed_Measure)
{
	/* 外环：角度环 输出经角度环LimitOutput限幅 即最大角速度限幅 */
	Cascade->Speed_Setpoint = PID_Calculate(&Cascade->Angle_PID, Angle_Target, Angle_Measure);

	/* 内环：角速度环 输出最终控制量 */
	return PID_Calculate(&Cascade->Speed_PID, Cascade->Speed_Setpoint, Speed_Measure);
}
//------------------------------------------------------------------------------

