/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "motor.h"
#include "gyro.h"
#include "encoder.h"
#include "comm.h"
#include "control.h"
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define SRV_REPORT_MS   (100u)     /* 串口调试打印周期（100ms，10Hz）*/
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static uint16_t hb_cnt = 0;     /* 心跳计数器：25 x 20ms = 500ms */

/* 按键启动任务（PA0）：按下 -> 发 FB_START=1 通知上位机开始任务 */
static volatile uint8_t s_start_req = 0u;
static uint8_t s_key_last = 0u;
static uint8_t s_key_cnt  = 0u;

/* TIM2 中断：20 ms 控制节拍 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM2)
  {
    Encoder_Update();      /* 读 TIM3/TIM4，算 20ms 增量与 mm/s */

    /* D 测试模式：只有在【上位机没有发数据】时才生效，
       一旦香橙派开始发帧，自动退回任务模式，不需要手动发 D0 */
    if ((Motor_GetTestDuty() != 0u) &&
        ((HAL_GetTick() - Comm_GetLastRxMs()) >= 200u))
    {
      Motor_TestUpdate();  /* 直接输出原始占空比，跳过状态机 */
      g_dbg.spd_l = Encoder_GetSpeedL();
      g_dbg.spd_r = Encoder_GetSpeedR();
    }
    else
    {
      if (Motor_GetTestDuty() != 0u) { Motor_TestDuty(0u); }
      Control_Update();    /* 状态机 + 速度环 + PWM + 舵机 */
    }

    /* ---------- 按键 PA0：按下 -> 通知上位机启动任务 ---------- */
    {
      uint8_t raw = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_SET) ? 1u : 0u;

      if (raw != s_key_last)
      {
        if (++s_key_cnt >= 2u)          /* 40ms 消抖 */
        {
          s_key_last = raw;
          s_key_cnt  = 0u;
          if (raw) { s_start_req = 1u; }
        }
      }
      else
      {
        s_key_cnt = 0u;
      }
    }

    /* ---------- 心跳：PB2 板载绿灯，每 500ms 翻转一次 ---------- */
    if (++hb_cnt >= 25u)
    {
      hb_cnt = 0u;
      HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_2);
    }
  }
}

/* UART 空闲/DMA 完成回调：按串口分发给各模块 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  /* DMA 半传输事件必须忽略：
     这个回调在 HT 时也会被调用（Size = 缓冲一半），而 HAL 在 HT 时并不停止 DMA，
     重挂会返回 BUSY；等到随后的 IDLE/TC，HAL 报的是“从缓冲区开头算起的总长度”，
     如果 HT 时已经处理过，前半段就会被【重复解析】一次（一次性命令会被执行两遍）。
     忽略 HT 不会丢数据：后面的 IDLE/TC 会一次性报完整长度。*/
  if (HAL_UARTEx_GetRxEventType(huart) == HAL_UART_RXEVENT_HT)
  {
    return;
  }

  if (huart->Instance == USART6)
  {
    GYRO_RxCallback(Size);      /* 陀螺仪 JY61P */
  }
  else if ((huart->Instance == USART2) || (huart->Instance == USART3))
  {
    COMM_RxCallback(huart, Size);   /* 上位机命令：USART2 或 USART3 都接 */
  }
}

/* UART 错误回调：溢出 / 帧错误 / 噪声。
   HAL 在 DMA 接收模式下遇到错误会把接收关掉，这里必须立刻重新挂上，
   否则之后永远收不到数据（现象：发命令没反应，只能按复位）。*/
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART6)
  {
    GYRO_RxWatchdog();
  }
  else if ((huart->Instance == USART2) || (huart->Instance == USART3))
  {
    Comm_TxError(huart);   /* 发送侧登记：主循环会复位发送指针 */
    Comm_RxWatchdog();     /* 接收侧立刻重新挂上 DMA */
  }
}

/* DMA 发送完成：把发送环形的已发长度推进，并继续发剩下的 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if ((huart->Instance == USART2) || (huart->Instance == USART3))
  {
    Comm_TxComplete(huart);
  }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
  /* 上电后第一时间把四路电机输入拉低：
     复位后 GPIO 是浮空的，到 MX_TIM1_Init() 把它们配成复用输出之间有一段空窗，
     AT8236 的输入悬空会捡噪声，导致电机随机抽动。
     注意：这里只能缩短窗口；根治办法是在 AT8236 的 AIN1/AIN2/BIN1/BIN2 上加 10k 下拉电阻。 */
  {
    GPIO_InitTypeDef motor_pin = {0};

    __HAL_RCC_GPIOE_CLK_ENABLE();

    motor_pin.Pin   = GPIO_PIN_9 | GPIO_PIN_11 | GPIO_PIN_13 | GPIO_PIN_14;
    motor_pin.Mode  = GPIO_MODE_OUTPUT_PP;
    motor_pin.Pull  = GPIO_NOPULL;
    motor_pin.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOE, &motor_pin);

    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_9 | GPIO_PIN_11 | GPIO_PIN_13 | GPIO_PIN_14,
                      GPIO_PIN_RESET);
  }
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM5_Init();
  MX_USART2_UART_Init();
  MX_USART6_UART_Init();
  MX_TIM9_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
  Motor_Init();                    /* TIM1 四路 PWM，电机初始为停止 */
  Encoder_Init();                  /* TIM3/TIM4 编码器 */
  GYRO_Init();                     /* USART6 陀螺仪（DMA + IDLE）*/
  Comm_Init();                     /* USART2 上位机（DMA + IDLE）*/

  /* 舵机：TIM9 CH1 = PE5（相机俯仰），CH2 = PE6（夹爪）*/
  HAL_TIM_PWM_Start(&htim9, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim9, TIM_CHANNEL_2);

  Control_Init();                  /* 状态机复位 + 舵机归位 */

  /* PA0 是按键输入、板上没有外部下拉：改用内部下拉，
     否则引脚悬空可能被读成高 -> 上电约 40ms 就误发一次“启动”通知。
     （如果按键是“按下接地”的接法，这里要改成 GPIO_PULLUP 并把读电平反过来）*/
  {
    GPIO_InitTypeDef key = {0};

    key.Pin  = GPIO_PIN_0;
    key.Mode = GPIO_MODE_INPUT;
    key.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(GPIOA, &key);
  }

  HAL_TIM_Base_Start_IT(&htim2);   /* 20 ms 控制节拍：放在所有初始化之后 */
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  /* 50Hz 角度上报周期（上位机靠连续角度累计转角，必须开）*/
  #define ANGLE_REPORT_MS   20u    /* 50Hz，上位机靠它累计转角 */

  static uint32_t last_ang_ms = 0;
  static uint32_t last_rep_ms = 0;
  while (1)
  {
    Comm_SendTask();               /* 上行待发帧（STRAIGHT_DONE / START）*/

    /* ===== 串口接收看门狗：每 500ms 检查一次，出错自动恢复 ===== */
    {
      static uint32_t last_uart_wd = 0;

      if ((HAL_GetTick() - last_uart_wd) >= 500u)
      {
        last_uart_wd = HAL_GetTick();
        Comm_RxWatchdog();
        GYRO_RxWatchdog();
      }
    }




    /* ===== 把香橙派发来的命令逐条打到调试口（USART3）===== */
    {
      uint8_t lc;
      int16_t lv;

      while (Comm_GetLog(&lc, &lv))
      {
        char lb[24];
        int  ln = sprintf(lb, "<%u %d>\r\n", (unsigned)lc, (int)lv);
        Comm_DebugPut(lb, (uint16_t)ln);
      }
    }

    /* 按键按下 -> 发 00,1 通知上位机开始任务（FB_START=0x00，值 1）*/
    if (s_start_req)
    {
      s_start_req = 0u;
      Comm_SendStart(1u);
    }

    /* ===== 每 100ms 打印调试信息 ===== */
    if ((HAL_GetTick() - last_rep_ms) >= SRV_REPORT_MS)
    {
      char b[176];
      int  n;

      last_rep_ms = HAL_GetTick();

      float kx, ky;
      Control_GetKp(&kx, &ky);

      n = sprintf(b, "st=%u I1=%d I2=%d V=%d W=%d TL=%d TR=%d L=%d R=%d kx=%d ky=%d kk=%u Vb=%d d=%u ue=%lu td=%lu\r\n",
                  (unsigned)g_dbg.state,
                  (int)g_dbg.y_px,                 /* I1: 前后误差 px */
                  (int)g_dbg.x_px,                 /* I2: 转向误差 px */
                  (int)(g_dbg.v * 10.0f),          /* V : 前进分量 x10 */
                  (int)(g_dbg.w * 10.0f),          /* W : 转向分量 x10 */
                  (int)g_dbg.tgt_l,                /* TL: 左轮目标 mm/s */
                  (int)g_dbg.tgt_r,                /* TR: 右轮目标 mm/s */
                  (int)g_dbg.spd_l,                /* L : 左轮实测 mm/s */
                  (int)g_dbg.spd_r,                /* R : 右轮实测 mm/s */
                  (int)(kx * 1000.0f),             /* kx x1000 */
                  (int)(ky * 1000.0f),             /* ky x1000 */
                  (unsigned)Motor_GetKickPct(),    /* kk: 学到的起转占空比 % */
                  (int)(Motor_GetVbat() * 10.0f),  /* Vb: 电池电压 x10 */
                  (unsigned)Motor_GetTestDuty(),   /* d : D 测试占空比（正常 0）*/
                  (unsigned long)Comm_GetUartErr(), /* ue: 串口错误次数 */
                  (unsigned long)Comm_GetTxDrop()); /* td: 发送缓冲满丢弃字节数 */
      Comm_DebugPut(b, (uint16_t)n);
    }

    /* 周期上报绝对角度 0~360（ANGLE_REPORT_MS = 0 时关闭）*/
    if ((ANGLE_REPORT_MS != 0u) &&
        ((HAL_GetTick() - last_ang_ms) >= ANGLE_REPORT_MS))
    {
      last_ang_ms = HAL_GetTick();

      float y = GYRO_GetYaw();
      uint16_t a360 = (y < 0.0f) ? (uint16_t)(y + 360.0f) : (uint16_t)y;
      Comm_SendAngle(a360);
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
