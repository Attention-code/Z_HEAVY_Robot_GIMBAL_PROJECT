// =============================== 引入头文件 ===============================
#include "led.hpp"

#include <math.h>

#include "cmsis_os.h"

// =============================== 宏定义区 ===============================
/* 1 SPI 字节 = 1 个 WS2812 位，MSB first。
 * 0 码 0x60 = 0110 0000 -> 高 2 位 = 0.4us @5MHz
 * 1 码 0x78 = 0111 1000 -> 高 4 位 = 0.8us @5MHz */
#define WS2812_BIT0 0x60U
#define WS2812_BIT1 0x78U

#define WS2812_SPI_HZ 5000000U    /* SPI 目标比特率 5MHz */
#define WS2812_RGB_BYTES 24U      /* 1 颗灯 24 位 */
#define WS2812_RESET_BYTES 180U   /* 180 * 1.6us = 288us 低电平，满足新旧版本锁存时间 */
#define WS2812_TX_TIMEOUT_MS 5U   /* 单帧发送超时，防止异常时长时间阻塞任务 */

/* 心跳参数：任务 1kHz 打卡，超过 TIMEOUT 判死；灯 500ms 闪一次 */
#define LED_KICK_TIMEOUT_TICKS 200u  // 打卡超时阈值（tick，1tick=1ms）
#define LED_BLINK_PERIOD_TICKS 500u  // 闪烁周期（tick）

/* 呼吸渐变参数 */
#define LED_HUE_SPEED 90.0f       // 色相旋转速度（度/秒），4s 转完一圈彩虹
#define LED_BREATH_PERIOD_S 2.0f  // 呼吸周期（秒）
#define LED_BREATH_V_MAX 0.50f    // 呼吸最高亮度（调试用，需肉眼可辨）
#define LED_BREATH_V_MIN 0.10f    // 呼吸最低亮度
#define LED_PI 3.14159265f

/* 上电自检颜色（低亮绿，区分"驱动已通"与"任务心跳态"） */
#define LED_SELFTEST_R 0U
#define LED_SELFTEST_G 40U
#define LED_SELFTEST_B 0U

// =============================== 变量区 ===============================
/* 各任务最近一次打卡时刻（tick） */
static volatile uint32_t task_kick_tick[LED_TASK_COUNT] = {0};

/* SPI6 是否已成功初始化（失败允许下次重试） */
static volatile bool led_ready = false;

SPI_HandleTypeDef WS2812_SPI_UNIT;

// =============================== 函数实现 ===============================
/**
 * @brief  初始化 WS2812 所用的 SPI6 硬件
 * @retval true 成功 / false 失败（可重复调用重试）
 * @note   时钟链：SPI6 内核时钟显式挂到 PCLK4，分频按运行时实际频率计算，
 *         目标 SPI 比特率 5MHz。
 *         本编码 1 字节 = 1 个 WS2812 位：2 位高电平 = 0 码（T0H=0.4us），
 *         4 位高电平 = 1 码（T1H=0.8us），恰好符合 WS2812B 时序。
 *         接线：WS2812 DIN -> PA7（SPI6_MOSI），SCK 无需接线，共地。
 */
static bool LED_SPI_Init(void)
{
  /* 显式配置 SPI6 内核时钟源为 PCLK4（不依赖复位默认值） */
  RCC_PeriphCLKInitTypeDef spi6_clk = {0};
  spi6_clk.PeriphClockSelection = RCC_PERIPHCLK_SPI6;
  spi6_clk.Spi6ClockSelection = RCC_SPI6CLKSOURCE_D3PCLK1;
  if (HAL_RCCEx_PeriphCLKConfig(&spi6_clk) != HAL_OK) {
    return false;
  }

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_SPI6_CLK_ENABLE();

  /* 复位 SPI6：清掉可能在其它上下文残留的配置，保证从已知状态起步 */
  __HAL_RCC_SPI6_FORCE_RESET();
  __HAL_RCC_SPI6_RELEASE_RESET();

  /* PA5 = SPI6_SCK（悬空即可），PA7 = SPI6_MOSI（接 DIN），两者均为 AF8 */
  GPIO_InitTypeDef gpio = {0};
  gpio.Pin = GPIO_PIN_5 | GPIO_PIN_7;
  gpio.Mode = GPIO_MODE_AF_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  gpio.Alternate = GPIO_AF8_SPI6;
  HAL_GPIO_Init(GPIOA, &gpio);

  /* 按实际内核频率选择分频（MBR），取不超过 5MHz 的最大频率档：
   * 40MHz -> /8 = 5MHz。寄存器读不回来时按 40MHz 兜底，避免跑飞变 20MHz。 */
  uint32_t kernel_hz = HAL_RCCEx_GetD3PCLK1Freq();
  if (kernel_hz == 0U) {
    kernel_hz = 40000000U;
  }
  uint32_t mbr = 0;
  while ((mbr < 7U) && ((kernel_hz >> (mbr + 1U)) > WS2812_SPI_HZ)) {
    mbr++;
  }

  WS2812_SPI_UNIT.State = HAL_SPI_STATE_RESET;   /* 强制走完整初始化流程 */
  WS2812_SPI_UNIT.Instance = SPI6;
  WS2812_SPI_UNIT.Init.Mode = SPI_MODE_MASTER;
  WS2812_SPI_UNIT.Init.Direction = SPI_DIRECTION_2LINES;
  WS2812_SPI_UNIT.Init.DataSize = SPI_DATASIZE_8BIT;
  WS2812_SPI_UNIT.Init.CLKPolarity = SPI_POLARITY_LOW;
  WS2812_SPI_UNIT.Init.CLKPhase = SPI_PHASE_1EDGE;
  WS2812_SPI_UNIT.Init.NSS = SPI_NSS_SOFT;
  WS2812_SPI_UNIT.Init.BaudRatePrescaler = mbr << SPI_CFG1_MBR_Pos;
  WS2812_SPI_UNIT.Init.FirstBit = SPI_FIRSTBIT_MSB;
  WS2812_SPI_UNIT.Init.TIMode = SPI_TIMODE_DISABLE;
  WS2812_SPI_UNIT.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  if (HAL_SPI_Init(&WS2812_SPI_UNIT) != HAL_OK) {
    return false;
  }

  __HAL_SPI_ENABLE(&WS2812_SPI_UNIT);
  return true;
}

/**
 * @brief  初始化 LED 指示灯（SPI6 + 上电自检）
 * @retval 0 成功 / -1 失败
 * @note   建议在调度器启动前调用（MCU_Init），避免多任务并发配置 RCC。
 *         上电先点亮一帧低亮绿：灯亮说明驱动通路正常，随后由心跳接管。
 */
int LED_Init(void)
{
  if (!LED_SPI_Init()) {
    led_ready = false;
    return -1;
  }
  led_ready = true;

  /* 上电自检：确认 SPI 通路能点灯，否则后续心跳再漂亮也无意义 */
  WS2812_Ctrl(LED_SELFTEST_R, LED_SELFTEST_G, LED_SELFTEST_B);
  return 0;
}

/**
 * @brief  查询 LED 驱动是否就绪
 */
bool LED_IsReady(void)
{
  return led_ready;
}

/**
 * @brief  控制 WS2812 灯带颜色输出
 * @param  r: 红色分量（0~255）
 * @param  g: 绿色分量（0~255）
 * @param  b: 蓝色分量（0~255）
 * @note   通过 SPI 发送 RGB 颜色数据到 WS2812 灯带，尾部补零凑出锁存时间
 */
void WS2812_Ctrl(uint8_t r, uint8_t g, uint8_t b)
{
  if (!led_ready) {
    /* 未就绪则尝试初始化，失败直接返回（不阻塞调用者，下次再试） */
    if (LED_Init() != 0) {
      return;
    }
  }

  /* 发送缓冲放静态区：单帧 204 字节，任务栈只有 2KB，
     用 static 可避免每帧压栈（调用点仅有 LED_Init 与 Detect_Task，不会并发） */
  static uint8_t txbuf[WS2812_RGB_BYTES + WS2812_RESET_BYTES] = {0};

  for (uint32_t i = 0; i < 8U; i++) {
    txbuf[7U - i] = ((g >> i) & 0x01U) ? WS2812_BIT1 : WS2812_BIT0;   /* G */
    txbuf[15U - i] = ((r >> i) & 0x01U) ? WS2812_BIT1 : WS2812_BIT0;  /* R */
    txbuf[23U - i] = ((b >> i) & 0x01U) ? WS2812_BIT1 : WS2812_BIT0;  /* B */
  }
  /* 后 180 字节保持 0：MOSI 持续低电平，凑足 >50us 的锁存（RESET）时间。
   * 一次性发完，避免逐字节调用带来的时间抖动。 */
  HAL_SPI_Transmit(&WS2812_SPI_UNIT, txbuf, sizeof(txbuf), WS2812_TX_TIMEOUT_MS);
}

/**
 * @brief  HSV 色彩空间转换为 RGB 色彩
 * @param  h: 色相（Hue，0~360）
 * @param  s: 饱和度（Saturation，0~1）
 * @param  v: 明度（Value，0~1）
 * @retval RGB 结构体（r/g/b 分量 0~255）
 * @note   用于实现亮度恒定的渐变颜色效果
 */
RGB HSV_to_RGB(float h, float s, float v)
{
  float r, g, b;
  int i;
  float f, p, q, t;

  if (s == 0.0f) {
    r = g = b = v;
  }
  else {
    h /= 60.0f;
    i = (int)h;
    f = h - i;
    p = v * (1.0f - s);
    q = v * (1.0f - s * f);
    t = v * (1.0f - s * (1.0f - f));

    switch (i % 6) {
      case 0:
        r = v;
        g = t;
        b = p;
        break;
      case 1:
        r = q;
        g = v;
        b = p;
        break;
      case 2:
        r = p;
        g = v;
        b = t;
        break;
      case 3:
        r = p;
        g = q;
        b = v;
        break;
      case 4:
        r = t;
        g = p;
        b = v;
        break;
      case 5:
      default:
        r = v;
        g = p;
        b = q;
        break;
    }
  }

  RGB rgb = {.r = (uint8_t)(r * 255), .g = (uint8_t)(g * 255), .b = (uint8_t)(b * 255)};
  return rgb;
}

/**
 * @brief  LED 渐变控制循环（流水灯逻辑）
 * @note   每次调用推进色相变化，产生平滑渐变效果
 */
void LED_Loop()
{
  static float hue = 0.0f;

  // hue 取值范围 0~360，用于控制颜色
  hue += 2.0f;
  if (hue >= 360.0f) hue -= 360.0f;

  // 固定饱和度 1.0、亮度 0.3（可调节亮度强度）
  RGB color = HSV_to_RGB(hue, 1.0f, 0.3f);
  WS2812_Ctrl(color.r, color.g, color.b);
}

/**
 * @brief  任务打卡：汇报本任务存活
 * @param  id: 任务编号（LED_TaskID_t）
 * @note   各被监控任务在主循环内调用，记录当前系统 tick
 */
void LED_TaskKick(LED_TaskID_t id)
{
  if (id < LED_TASK_COUNT) {
    task_kick_tick[id] = osKernelSysTick();
  }
}

/**
 * @brief  LED 心跳：根据各任务打卡情况刷灯
 * @note   由 Detect_Task 周期调用（建议 ≥100ms 一次）
 *         - 全部任务存活：彩虹渐变 + 呼吸亮度
 *         - 有任务超时：红灯 500ms 周期闪烁
 *         - LED 完全冻结：Detect_Task 自身或调度器异常
 */
void LED_Heartbeat(void)
{
  uint32_t now = osKernelSysTick();

  // 检查所有任务打卡是否超时
  bool all_alive = true;
  for (int i = 0; i < LED_TASK_COUNT; i++) {
    if ((now - task_kick_tick[i]) > LED_KICK_TIMEOUT_TICKS) {
      all_alive = false;
      break;
    }
  }

  if (all_alive) {
    // ---- 正常态：彩虹渐变 + 呼吸亮度 ----
    static float hue = 0.0f;
    static uint32_t last_tick = 0;

    // 计算距上次调用的时长（限幅防止卡顿/异常态恢复后跳变）
    float dt = (last_tick == 0U) ? 0.0f : (float)(now - last_tick) * 0.001f;
    if (dt > 0.5f) dt = 0.5f;
    last_tick = now;

    hue += LED_HUE_SPEED * dt;  // 色相持续旋转，红橙黄绿青蓝紫循环
    if (hue >= 360.0f) hue -= 360.0f;

    // 正弦呼吸：亮度在 V_MIN ~ V_MAX 之间平滑往复
    float breath = 0.5f + 0.5f * sinf(2.0f * LED_PI * (float)now * 0.001f / LED_BREATH_PERIOD_S);
    float v = LED_BREATH_V_MIN + (LED_BREATH_V_MAX - LED_BREATH_V_MIN) * breath;

    RGB color = HSV_to_RGB(hue, 1.0f, v);
    WS2812_Ctrl(color.r, color.g, color.b);
  }
  else {
    // ---- 异常态：红灯 500ms 闪烁 ----
    static uint32_t last_toggle_tick = 0;
    static bool blink_on = false;
    static bool led_updated = false;

    if (now - last_toggle_tick >= LED_BLINK_PERIOD_TICKS) {
      last_toggle_tick = now;
      blink_on = !blink_on;
    }

    bool on = blink_on;
    if (on != led_updated) {
      led_updated = on;
      if (on) {
        WS2812_Ctrl(60, 0, 0);  // 红
      }
      else {
        WS2812_Ctrl(0, 0, 0);  // 灭
      }
    }
  }
}
