#include "CAN_f302R8.h"
// #define Uart1_Println(s) CANtest.Uart1_Println(s)
 //#define Uart1_Print(s) CANtest.Uart1_Print(s)
#define CANID_0 0x5FC
#define CANID_1 0x5FD
#define CANID_2 0x5FE
#define CAN_RX_ID 0x5FC
#define CAN_RX_Mask 0x7FC

Can_com CANtest;
CAN_HandleTypeDef lcan1;
CAN_FilterTypeDef canfilterconfig;
uint32_t TxMailbox0,TxMailbox1;
uint32_t now = 0, last_blink = 0, last_tx = 0, last_irq_report = 0;
volatile bool rx_print_pending = false;
volatile bool tx_response_pending = false;
extern CAN_TxHeaderTypeDef TxHeader;
extern CAN_RxHeaderTypeDef lastRxHeader;
extern uint8_t TxData[8];
extern uint8_t RxData[8];

void SystemClock_Config1(void);


void setup() {
    HAL_Init();             // 1. same as Can_test.cpp
    CANtest.MX_USART1_UART_Init();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIO_InitTypeDef led;
    led.Pin = GPIO_PIN_13;  // PB13 = LED
    led.Mode = GPIO_MODE_OUTPUT_PP;
    led.Pull = GPIO_NOPULL;
    led.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &led);
    
    // Blink 3 times to show we're alive
   CANtest.Uart1_Println("Blinking LED...");
    for(int i=0; i<3; i++) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_SET);
        HAL_Delay(200);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_RESET);
        HAL_Delay(200);
    }
    delay(1000);

    //SystemClock_Config1();  // 2. configure clocks BEFORE serial (same as Can_test.cpp)
    CANtest.HAL_CAN_NPInit(&lcan1);
    CANtest.MX_USART1_UART_Init();
   
    CANtest.MX_CAN1_Init(&lcan1);
    CANtest.Can_cofig_filter(&lcan1, &canfilterconfig);
    HAL_StatusTypeDef StartResult = HAL_CAN_Start(&lcan1);
    if (StartResult != HAL_OK)
    {
        char buf[32];
        CANtest.Uart1_Print("CAN start Failed! Error code: ");
        snprintf(buf, sizeof(buf), "%d", StartResult);
        CANtest.Uart1_Println(buf);
        CANtest.Uart1_Print("CAN Error: ");
        snprintf(buf, sizeof(buf), "0x%lX", HAL_CAN_GetError(&lcan1));
        CANtest.Uart1_Println(buf);
        CANtest.Uart1_Print("After start - CAN MCR: 0x");
        snprintf(buf, sizeof(buf), "%lX", CAN->MCR);
        CANtest.Uart1_Println(buf);
        CANtest.Uart1_Print("After start - CAN MSR: 0x");
        snprintf(buf, sizeof(buf), "%lX", CAN->MSR);
        CANtest.Uart1_Println(buf);
        delay(500);
        CANtest.CAN_Error_Handler();
    } else CANtest.Uart1_Println("CAN started successfully!");
    
}
extern "C" void HAL_UART_MspInit(UART_HandleTypeDef* huart)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(huart->Instance==USART1)
  {
    /* Peripheral clock enable */
    __HAL_RCC_USART1_CLK_ENABLE();
  
    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**USART1 GPIO Configuration    
    PA10     ------> USART1_RX (AF7)
    PA9      ------> USART1_TX (AF7)
    */
    GPIO_InitStruct.Pin = GPIO_PIN_10|GPIO_PIN_9;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  }
}


void loop() {
   now = HAL_GetTick();

  if (rx_print_pending) {
    rx_print_pending = false;
    char buffer[128];
    if (lastRxHeader.StdId == CANID_1) {
      // // This is a REQUEST frame from Device B
      // snprintf(buffer, sizeof(buffer),
      //          "RX #%lu [REQUEST from CANID_1]: id=0x%03lx dlc=%lu cmd=0x%02X",
      //          msg_Count, lastRxHeader.StdId, lastRxHeader.DLC, RxData[0]);
      delay(10);  // Simulate processing time before responding
    } else {
      // This is a DATA RESPONSE from Device A
      uint16_t* motor_para = CANtest.motor_parameters(RxData);
      snprintf(buffer, sizeof(buffer),
               "RX #%lu [MOTOR DATA] vel=%u torque=%u temp=%u current=%u",
               CANtest.msg_Count,
               motor_para[1],   // velocity
               motor_para[2],   // torque
               motor_para[3],   // temp
               motor_para[4]);  // current

      }
    CANtest.Uart1_Println(buffer);
  }
  if (now - last_tx >= 2000) {
    CANtest.Uart1_Println("=== [CANID_1] Sending REQUEST ===");
    uint8_t reqDatat[1] = { 0x01 };  // 0x01 = data request by convention
    TxHeader.DLC = 1;
    TxHeader.ExtId = 0;
    TxHeader.IDE = CAN_ID_STD;
    TxHeader.RTR = CAN_RTR_DATA;    // Plain data frame - NO RTR
    TxHeader.StdId = CANID_1;       // Sent by Device B
    TxHeader.TransmitGlobalTime = DISABLE;
    if (HAL_CAN_AddTxMessage(&lcan1, &TxHeader, reqDatat, &TxMailbox0) != HAL_OK) {
      char buf[64];
      CANtest.Uart1_Println("REQUEST TX FAILED");
      snprintf(buf, sizeof(buf), "CAN Error: 0x%08lX", HAL_CAN_GetError(&lcan1));
      CANtest.Uart1_Println(buf);
    }
    last_tx = now;
  }
}


void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CANtest.Uart1_Println("in the Rxfifo");
  if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &lastRxHeader, RxData) == HAL_OK) {
    CANtest.msg_Count++;
    if (lastRxHeader.StdId == CANID_1 && RxData[0] == 0x01) {
      CANtest.tx_response_pending = true;  
    }
    CANtest.rx_print_pending = true;
  }
}



void SystemClock_Config1(void)
{
  
  CANtest.Uart1_Println("Clock config !");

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
    CANtest.Uart1_Println("HAL_RCC_OscConfig FAILED");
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
    CANtest.Uart1_Println("HAL_RCC_ClockConfig FAILED");
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART1;
  PeriphClkInit.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK1;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    CANtest.Uart1_Println("HAL_RCCEx_PeriphCLKConfig FAILED");
    Error_Handler();
  }
  CANtest.Uart1_Println("Clock config SUCCESS!");
}
