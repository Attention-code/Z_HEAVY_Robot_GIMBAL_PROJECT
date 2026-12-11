# Yaw 轴接入 SMC 滑模控制 — 实施计划

## Context（背景）

- yaw 轴闭环当前处于关闭状态：`app_gimbal.c` 的 `Gimbal_Update` 中偏航分支清空串级 PID 并输出零力矩（L87-89，"陀螺仪跟随测试阶段关闭偏航闭环"）。
- 用户已完成 yaw 轴陀螺仪通道实测确认：yaw = `Gyro[2]`（`INS_Info.Yaw_Gyro`，[INS_Task.c#L144](USERS/Application/Task/Src/INS_Task.c)），与 `Config.h` 的 `IMU_GYRO_INDEX_YAW = 2U` 一致。
- SMC 组件已存在且可直接复用：`USERS/Components/Algorithm/alg_smc/slidingmodec.c/.h`
  - `SMC_Init(&smc, C, K, ref, error_eps, q, p, u_max, J, epsilon)`
  - `SMC_Tick(&smc, angle_now, angle_vel)` → 输出 `smc->u`（内部按 `u_max` 限幅）
  - `SMC_Reset(&smc)` 清运行时历史、保留参数（重新使能时调用）
  - `readme_c.md` 含 yaw 用法示例
- 反馈条件：`Yaw_TolAngle` 为连续总角（INS_Task L129-140 已做 ±180° wrap 展开），SMC 内部误差计算无需额外解卷绕；`Yaw_Gyro` 单位 deg/s。`SMC_Tick` 内部 `|error|<1.0` 分支按角度单位判断，用 deg 一致。
- 用户决定：RTT 8 通道波形全部换成 yaw SMC 调参曲线；首次上电 u_max = 1.5 N·m 小力矩起步，验证方向后再放开到 7。

## 修改内容

### 1. `USERS/Application/app/app_gimbal/app_gimbal.h`

- `Gimbal_Config_Typedef` 新增 yaw SMC 参数块（命名结构体，便于逐项注释）：
  ```c
  struct {
      float C;            /* 滑模面系数 */
      float K;            /* 滑模面趋近律增益 */
      float error_eps;    /* 误差死区 [deg] |e|小于该值输出0 */
      float q;            /* 终端滑模幂次分子 */
      float p;            /* 终端滑模幂次分母 */
      float u_max;        /* 输出力矩限幅 [N.m] */
      float J;            /* 等效转动惯量(整体增益缩放) */
      float epsilon;      /* 趋近律切换增益 */
  } Yaw_SMC;
  ```
  （`ref` 目标角是运行时量，不放进配置。）
- `Gimbal_Info_Typedef`：新增 `SMC Yaw_SMC_Ctl;` 运行时实例；`Yaw_Cascade` 字段保留（不删除，避免牵连别处引用）。
- `#include "slidingmodec.h"`。

### 2. `USERS/Application/app/app_gimbal/app_gimbal.c`

- `Gimbal_Init`：用 `Config.Yaw_SMC` 各字段调用 `SMC_Init(&Gimbal_Info.Yaw_SMC_Ctl, ...)`（ref 初值 0，`SMC_Reset` 会清历史）。
- `Gimbal_Update` 失能分支：增加 `SMC_Reset(&Gimbal_Info.Yaw_SMC_Ctl)`（与 `Cascade_PID_Calc_Clear` 并列），防止重新使能时 target_dot/target_ddot 历史跳变。
- 使能分支：将"偏航轴关闭闭环输出零力矩"替换为 SMC 闭环：
  ```c
  Gimbal_Info.Yaw_SMC_Ctl.target = Command->Yaw_Target;
  SMC_Tick(&Gimbal_Info.Yaw_SMC_Ctl,
           Gimbal_Info.Feedback.Yaw_Angle,   /* Yaw_TolAngle 连续角 */
           Gimbal_Info.Feedback.Yaw_Gyro);   /* Gyro[2] deg/s 已实测确认 */
  Gimbal_Info.Output.Torque_Yaw = Gimbal_Info.Yaw_SMC_Ctl.u;
  ```
- 保留原有 `Yaw_Torque_Limit` 输出限幅（双保险）。
- 不动 pitch 逻辑。

### 3. `USERS/Application/Task/Src/Control_Task.c`

- `Gimbal_Config` 增加 `Yaw_SMC` 初值（**u_max = 1.5f 起步**，其余为首版经验值，上机整定）：
  ```c
  .Yaw_SMC = { .C = 2.0f, .K = 30.0f, .error_eps = 0.05f,
               .q = 21.0f, .p = 27.0f, .u_max = 1.5f,
               .J = 0.02f, .epsilon = 0.5f },
  ```
  `J` 为整体增益缩放，初值取小保证首次上电温和；方向确认后按响应调大。
- RTT 8 通道波形（L112-119）**全部换成 yaw SMC 曲线**：
  ```
  ch0=目标角Yaw_Target[deg] ch1=当前角Yaw_TolAngle[deg] ch2=误差error[deg]
  ch3=Yaw_Gyro[deg/s] ch4=输出力矩Torque_Yaw[N.m] ch5=滑模面s
  ch6=电机反馈力矩DM_Yaw_Motor.Data.Torque[N.m] ch7=电机反馈速度DM_Yaw_Motor.Data.Velocity
  ```
  同步更新该处注释块说明。
- 文本日志：现有 `GYRO g0/g1/g2` 临时日志换成 yaw SMC 调参文本行（如 `YAW tgt ang err gyro u s`），旧 `PIT/GRAV/FW` 注释块保留不动。

## 关键风险与验证步骤

1. **方向验证（最重要）**：SMC 的 `u` 正方向必须与 yaw 角度/陀螺仪正方向一致。首次上电 u_max=1.5 N·m：给一个小目标角偏移，若云台反向加速或抖散，立即失能，然后在输出处取反（`-Yaw_SMC_Ctl.u`，或对 `Yaw_Gyro` 取反）再试。
2. **error_eps 死区**：静止时 |e|<0.05° 输出 0，可先观察静差，必要时调大。
3. **编译**：`cmake --build build/Debug` 通过（沿用 arm-none-eabi 工具链，不用 Keil）。
4. **上机流程**：u_max=1.5 验证方向 → 逐步放开到 7 → 调 C/K/epsilon/J 观察波形（目标角跟踪、滑模面收敛、无高频抖振）。
5. 遗留问题不阻塞本次接入：达妙电机反馈 mtq/mvel 恒 0（ch6/ch7 波形可顺带观测该异常）。

## 涉及文件

| 文件 | 改动 |
|---|---|
| USERS/Application/app/app_gimbal/app_gimbal.h | 配置结构体加 Yaw_SMC 参数块、运行时加 SMC 实例、include |
| USERS/Application/app/app_gimbal/app_gimbal.c | Init 初始化 SMC、失能分支 Reset、使能分支替换为 SMC_Tick 闭环 |
| USERS/Application/Task/Src/Control_Task.c | SMC 初值配置（u_max=1.5 起步）、RTT 波形 8 通道换 yaw SMC、文本日志换 YAW 行 |
