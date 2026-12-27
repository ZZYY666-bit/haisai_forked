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
#include "can.h"
#include "tim.h"
#include "usart.h"
#include "usb_host.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "rc_input.h"
#include <stdio.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
// TIM1 编码器原始计数，在 Keil Watch 查看
static volatile uint16_t prop_encoder_count = 0U;

// CAN 双驱动器只读查询状态
static volatile uint8_t can_dual_status = 0U;

// 地址1驱动器的回复
static volatile uint32_t can_dual_motor1_id = 0U;
static volatile uint8_t can_dual_motor1_length = 0U;
static volatile uint8_t can_dual_motor1_data[8] =
    {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};

// 地址2驱动器的回复
static volatile uint32_t can_dual_motor2_id = 0U;
static volatile uint8_t can_dual_motor2_length = 0U;
static volatile uint8_t can_dual_motor2_data[8] =
    {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};

// CAN 接收和发送变量
static volatile uint32_t can_dual_start_tick = 0U;
static volatile uint32_t can_dual_next_tick = 0U;
static volatile uint32_t can_dual_cycle_count = 0U;
static CAN_FilterTypeDef can_dual_filter;
static CAN_TxHeaderTypeDef can_dual_tx_header;
static CAN_RxHeaderTypeDef can_dual_rx_header;
static uint32_t can_dual_mailbox = 0U;
static uint8_t can_dual_tx_data[2] =
    {0x36U, 0x6BU};
static uint8_t can_dual_receive_data[8];
	
// 水平轴单次动作测试
static uint8_t can_motion_rx_byte = 0U;
static uint8_t can_motion_test_used = 0U;
static volatile uint32_t can_motion_command_count = 0U;

// 地址2位置动作：8个脉冲，约0.9度
static uint8_t can_motion_frame0[8] =
    {0xFDU, 0x00U, 0x00U, 0x1EU, 0x14U, 0x00U, 0x00U, 0x00U};

static uint8_t can_motion_frame1[5] =
    {0xFDU, 0x20U, 0x02U, 0x00U, 0x6BU};

// 地址2立即停止
static uint8_t can_motion_stop_frame[4] =
    {0xFEU, 0x98U, 0x00U, 0x6BU};

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void MX_USB_HOST_Process(void);

/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM6_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_CAN1_Init();
  MX_USB_HOST_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
    // 启动 PA15 油门输入捕获
  if (rc_input_start() != HAL_OK)
  {
    Error_Handler();
  }
  
  // 启动舵机台架测试输出
  if (rudder_test_start() != HAL_OK)
  {
    Error_Handler();
  }
  // 启动 TIM1 的 A、B 两相编码器计数
  if (HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL) != HAL_OK)
  {
	Error_Handler();
  }

  // 从计数范围的中间开始，方便观察增减
  __HAL_TIM_SET_COUNTER(&htim1, 32768U);
    // 接收所有 CAN 帧
  can_dual_filter.FilterBank = 0U;
  can_dual_filter.FilterMode = CAN_FILTERMODE_IDMASK;
  can_dual_filter.FilterScale = CAN_FILTERSCALE_32BIT;
  can_dual_filter.FilterIdHigh = 0U;
  can_dual_filter.FilterIdLow = 0U;
  can_dual_filter.FilterMaskIdHigh = 0U;
  can_dual_filter.FilterMaskIdLow = 0U;
  can_dual_filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
  can_dual_filter.FilterActivation = ENABLE;
  can_dual_filter.SlaveStartFilterBank = 14U;

  if (HAL_CAN_ConfigFilter(&hcan1, &can_dual_filter) != HAL_OK)
  {
    can_dual_status = 0U;
  }
  else if (HAL_CAN_Start(&hcan1) != HAL_OK)
  {
    can_dual_status = 0U;
  }
  else
  {
    can_dual_tx_header.StdId = 0U;
    can_dual_tx_header.ExtId = 0x100U;
    can_dual_tx_header.IDE = CAN_ID_EXT;
    can_dual_tx_header.RTR = CAN_RTR_DATA;
    can_dual_tx_header.DLC = 2U;
    can_dual_tx_header.TransmitGlobalTime = DISABLE;

    can_dual_status = 3U;
    can_dual_next_tick = HAL_GetTick();
  }

  

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */
    MX_USB_HOST_Process();

    /* USER CODE BEGIN 3 */
	    // 直接读取USART1收到的测试命令
    if (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_RXNE) != RESET)
    {
      // 直接读取数据寄存器，避免受到USART1发送日志状态影响
      can_motion_rx_byte = (uint8_t)(huart1.Instance->DR & 0xFFU);
      can_motion_command_count++;

      // H：让地址2水平轴小幅相对运动一次
      if (can_motion_rx_byte == 'H')
      {
        if (can_motion_test_used == 0U &&
            can_dual_status == 3U)
        {
          // 发送位置命令第1帧
          can_dual_tx_header.StdId = 0U;
          can_dual_tx_header.ExtId = 0x100U;
          can_dual_tx_header.IDE = CAN_ID_EXT;
          can_dual_tx_header.RTR = CAN_RTR_DATA;
          can_dual_tx_header.DLC = 8U;
          can_dual_tx_header.TransmitGlobalTime = DISABLE;

          if (HAL_CAN_AddTxMessage(&hcan1,
                                   &can_dual_tx_header,
                                   can_motion_frame0,
                                   &can_dual_mailbox) == HAL_OK)
          {
            // 发送位置命令第2帧
            can_dual_tx_header.ExtId = 0x101U;
            can_dual_tx_header.DLC = 5U;

            if (HAL_CAN_AddTxMessage(&hcan1,
                                     &can_dual_tx_header,
                                     can_motion_frame1,
                                     &can_dual_mailbox) == HAL_OK)
            {
              can_motion_test_used = 1U;
            }
            else
            {
              // 第二帧失败，立即停止地址2
              can_dual_tx_header.ExtId = 0x100U;
              can_dual_tx_header.DLC = 4U;

              HAL_CAN_AddTxMessage(&hcan1,
                                   &can_dual_tx_header,
                                   can_motion_stop_frame,
                                   &can_dual_mailbox);
            }
          }
        }
      }

      // S：立即停止地址2水平轴
      if (can_motion_rx_byte == 'S')
      {
        can_dual_tx_header.StdId = 0U;
        can_dual_tx_header.ExtId = 0x100U;
        can_dual_tx_header.IDE = CAN_ID_EXT;
        can_dual_tx_header.RTR = CAN_RTR_DATA;
        can_dual_tx_header.DLC = 4U;
        can_dual_tx_header.TransmitGlobalTime = DISABLE;

        HAL_CAN_AddTxMessage(&hcan1,
                             &can_dual_tx_header,
                             can_motion_stop_frame,
                             &can_dual_mailbox);
      }
    }
	    // 到查询时间后，先发送地址1的位置读取命令
    if (can_dual_status == 3U || can_dual_status == 4U)
    {
      if (HAL_GetTick() - can_dual_next_tick >= 200U)
      {
        can_dual_tx_header.ExtId = 0x100U;
        can_dual_tx_header.DLC = 2U;

        if (HAL_CAN_AddTxMessage(&hcan1,
                                 &can_dual_tx_header,
                                 can_dual_tx_data,
                                 &can_dual_mailbox) == HAL_OK)
        {
          can_dual_start_tick = HAL_GetTick();
          can_dual_status = 1U;
        }
        else
        {
          can_dual_status = 4U;
          can_dual_next_tick = HAL_GetTick();
        }
      }
    }

    // 读取当前等待的 CAN 回复
    if (can_dual_status == 1U || can_dual_status == 2U)
    {
      while (HAL_CAN_GetRxFifoFillLevel(&hcan1, CAN_RX_FIFO0) > 0U)
      {
        if (HAL_CAN_GetRxMessage(&hcan1,
                                 CAN_RX_FIFO0,
                                 &can_dual_rx_header,
                                 can_dual_receive_data) != HAL_OK)
        {
          can_dual_status = 4U;
          can_dual_next_tick = HAL_GetTick();
          break;
        }

        // 等待地址1的位置回复
        if (can_dual_status == 1U)
        {
          if (can_dual_rx_header.ExtId == 0x100U &&
              can_dual_rx_header.IDE == CAN_ID_EXT &&
              can_dual_rx_header.DLC == 7U &&
              can_dual_receive_data[0] == 0x36U &&
              can_dual_receive_data[6] == 0x6BU)
          {
            can_dual_motor1_id = can_dual_rx_header.ExtId;
            can_dual_motor1_length = can_dual_rx_header.DLC;

            can_dual_motor1_data[0] = can_dual_receive_data[0];
            can_dual_motor1_data[1] = can_dual_receive_data[1];
            can_dual_motor1_data[2] = can_dual_receive_data[2];
            can_dual_motor1_data[3] = can_dual_receive_data[3];
            can_dual_motor1_data[4] = can_dual_receive_data[4];
            can_dual_motor1_data[5] = can_dual_receive_data[5];
            can_dual_motor1_data[6] = can_dual_receive_data[6];
            can_dual_motor1_data[7] = 0U;

            // 收到地址1后，发送地址2的位置读取命令
            can_dual_tx_header.ExtId = 0x200U;

            if (HAL_CAN_AddTxMessage(&hcan1,
                                     &can_dual_tx_header,
                                     can_dual_tx_data,
                                     &can_dual_mailbox) == HAL_OK)
            {
              can_dual_start_tick = HAL_GetTick();
              can_dual_status = 2U;
            }
            else
            {
              can_dual_status = 4U;
              can_dual_next_tick = HAL_GetTick();
            }
          }
        }
        // 等待地址2的位置回复
        else if (can_dual_status == 2U)
        {
          if (can_dual_rx_header.ExtId == 0x200U &&
              can_dual_rx_header.IDE == CAN_ID_EXT &&
              can_dual_rx_header.DLC == 7U &&
              can_dual_receive_data[0] == 0x36U &&
              can_dual_receive_data[6] == 0x6BU)
          {
            can_dual_motor2_id = can_dual_rx_header.ExtId;
            can_dual_motor2_length = can_dual_rx_header.DLC;

            can_dual_motor2_data[0] = can_dual_receive_data[0];
            can_dual_motor2_data[1] = can_dual_receive_data[1];
            can_dual_motor2_data[2] = can_dual_receive_data[2];
            can_dual_motor2_data[3] = can_dual_receive_data[3];
            can_dual_motor2_data[4] = can_dual_receive_data[4];
            can_dual_motor2_data[5] = can_dual_receive_data[5];
            can_dual_motor2_data[6] = can_dual_receive_data[6];
            can_dual_motor2_data[7] = 0U;

            can_dual_cycle_count++;
            can_dual_status = 3U;
            can_dual_next_tick = HAL_GetTick();
          }
        }
      }
    }

    // 每台等待500 ms仍没收到有效回复，本轮记为失败
    if (can_dual_status == 1U || can_dual_status == 2U)
    {
      if (HAL_GetTick() - can_dual_start_tick >= 500U)
      {
        can_dual_status = 4U;
        can_dual_next_tick = HAL_GetTick();
      }
    }
	// 读取当前计数，不控制电机
    prop_encoder_count = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
	rudder_test_process();
	// 读取油门输入状态，定时打印测量结果
    rc_input_process();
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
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
