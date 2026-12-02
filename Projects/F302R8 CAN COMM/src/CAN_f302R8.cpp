#include "CAN_f302R8.h"
#define CANID_1 0x5FD
uint8_t TxData[8];
uint8_t RxData[8];
Can_com CANcomm;

UART_HandleTypeDef hUart1;
CAN_TxHeaderTypeDef TxHeader;
CAN_RxHeaderTypeDef lastRxHeader;


void Can_com::Uart1_Print(const char *s) {
  HAL_UART_Transmit(&hUart1, (uint8_t*)s, strlen(s), HAL_MAX_DELAY);

}

void Can_com::Uart1_Println(const char *s) {
  HAL_UART_Transmit(&hUart1, (uint8_t*)s, strlen(s), HAL_MAX_DELAY);
  const char newline[3] = "\r\n";
  HAL_UART_Transmit(&hUart1, (uint8_t*)newline, 2, HAL_MAX_DELAY);
}

void Can_com:: Can_cofig_filter(CAN_HandleTypeDef* hcan,CAN_FilterTypeDef *sFilterConfig)
{
  sFilterConfig->FilterActivation = CAN_FILTER_ENABLE;
  sFilterConfig->FilterBank = 0;
  sFilterConfig->FilterFIFOAssignment = CAN_RX_FIFO0;
  //canfilterconfig.FilterIdHigh = 0x0000;
  sFilterConfig->FilterIdLow = 0x0000;
  // canfilterconfig.FilterMaskIdHigh = 0x0000;
  sFilterConfig->FilterMaskIdLow = 0x0000;
  sFilterConfig->FilterMode = CAN_FILTERMODE_IDMASK;
  sFilterConfig->FilterScale = CAN_FILTERSCALE_16BIT;
  sFilterConfig->SlaveStartFilterBank = 13; 
  HAL_StatusTypeDef ConfigResult = HAL_CAN_ConfigFilter(hcan, sFilterConfig);
  if (ConfigResult != HAL_OK)
  {
    char buf[32];
    snprintf(buf, sizeof(buf), "%d", ConfigResult);
    Uart1_Println(buf);
    Uart1_Print("CAN Error: ");
    snprintf(buf, sizeof(buf), "0x%lX", HAL_CAN_GetError(hcan));
    Uart1_Println(buf);
    CAN_Error_Handler();
  }
  else Uart1_Println("CAN Config Success!");
 
}

void Can_com::CAN_Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
    Uart1_Println("In the error loop");
  }

}

void  Can_com::HAL_CAN_NPInit(CAN_HandleTypeDef* hcan)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  __HAL_RCC_CAN1_CLK_ENABLE();
  __HAL_RCC_USART1_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();


  /**CAN GPIO Configuration
  PA11     ------> CAN1_RX (AF9)
  PA12     ------> CAN1_TX (AF9)
  */
  GPIO_InitStruct.Pin = GPIO_PIN_11|GPIO_PIN_12;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF9_CAN;  
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);  
    

  /**USART2 GPIO Configuration    
  PA10     ------> USART2_RX (AF8)
  PA9     ------> USART2_TX (AF8)
  */
  GPIO_InitStruct.Pin = GPIO_PIN_10|GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF7_USART1;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  HAL_NVIC_SetPriority(USB_HP_CAN_TX_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(USB_HP_CAN_TX_IRQn);
  HAL_NVIC_SetPriority(USB_LP_CAN_RX0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(USB_LP_CAN_RX0_IRQn);
  HAL_NVIC_SetPriority(CAN_SCE_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(CAN_SCE_IRQn);

  //CAN Interrupts

  HAL_NVIC_SetPriority(USB_HP_CAN_TX_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(USB_HP_CAN_TX_IRQn);
  HAL_NVIC_SetPriority(USB_LP_CAN_RX0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(USB_LP_CAN_RX0_IRQn);
  HAL_NVIC_SetPriority(CAN_SCE_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(CAN_SCE_IRQn);
    
}

void Can_com::MX_USART1_UART_Init(void)
{   
  hUart1.Instance = USART1;
  hUart1.Init.BaudRate = 115200;
  hUart1.Init.WordLength = UART_WORDLENGTH_8B;
  hUart1.Init.StopBits = UART_STOPBITS_1;
  hUart1.Init.Parity = UART_PARITY_NONE;
  hUart1.Init.Mode = UART_MODE_TX_RX;
  hUart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  hUart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&hUart1) != HAL_OK)
  {
    Error_Handler();
  }
}
void Can_com::MX_CAN1_Init(CAN_HandleTypeDef*hcan)
{
  Uart1_Println("CAN init Starting......");
  if (RCC->APB1ENR & RCC_APB1ENR_CANEN) Uart1_Print("CAN clock ENABLED in RCC"); 
  else Uart1_Println("CAN clock NOT enabled in RCC");
  hcan->Instance = CAN;
  hcan->Init.Prescaler = 2; 
  hcan->Init.Mode = CAN_MODE_NORMAL;  
  hcan->Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan->Init.TimeSeg1 = CAN_BS1_2TQ;  
  hcan->Init.TimeSeg2 = CAN_BS2_5TQ;   
  hcan->Init.TimeTriggeredMode = DISABLE;
  hcan->Init.AutoBusOff = DISABLE;
  hcan->Init.AutoWakeUp = DISABLE;
  hcan->Init.AutoRetransmission = ENABLE;  
  hcan->Init.ReceiveFifoLocked = DISABLE;
  hcan->Init.TransmitFifoPriority = DISABLE;

  Uart1_Println("Calling HAL_CAN_Init...");
  HAL_StatusTypeDef initResult = HAL_CAN_Init(hcan);
  
  if (initResult != HAL_OK)
  {
    Can_com::Uart1_Print("CAN init Failed! Error code: ");
    delay(500);

}
    Uart1_Println("CAN init SUCCESS!");
}



void Can_com::SystemClock_Config(void)
{
  Uart1_Println("Clock config !");

  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Uart1_Println("HAL_RCC_OscConfig FAILED");
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Uart1_Println("HAL_RCC_ClockConfig FAILED");
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART1;
  PeriphClkInit.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK1;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Uart1_Println("HAL_RCCEx_PeriphCLKConfig FAILED");
    Error_Handler();
  }
  Uart1_Println("Clock config SUCCESS!");
}

inline uint8_t Can_com::unpack_u8(const uint8_t *buf, uint8_t offset) {
  return buf[offset];
}

inline uint16_t Can_com::unpack_u16(const uint8_t *buf, uint8_t offset) {
  return ((uint16_t)buf[offset] << 8) | buf[offset + 1];
}

inline uint32_t Can_com::unpack_u32(const uint8_t *buf, uint8_t offset) {
  return ((uint32_t)buf[offset    ] << 24) |
          ((uint32_t)buf[offset + 1] << 16) |
          ((uint32_t)buf[offset + 2] <<  8) |
          (uint32_t)buf[offset + 3];
}

uint16_t* Can_com::motor_parameters(uint8_t RxData[])
{
  static uint16_t params[5];
  params[0] = unpack_u8 (RxData, 0);   // frameIdx
  params[1] = unpack_u16(RxData, 1);   
  params[2] = unpack_u16(RxData, 3);   
  params[3] = unpack_u8 (RxData, 5);   
  params[4] = unpack_u16(RxData, 6);  
  return params;
}
