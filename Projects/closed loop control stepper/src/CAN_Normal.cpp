#include <Arduino.h>
//#include "stm32f4xx_hal_can.h"
#include <stdint.h>
#define CANID_0 0x5FC
#define CANID_1 0x5FD
#define CANID_2 0x5FE
#define CAN_RX_ID 0x5FC
#define CAN_RX_Mask 0x7FC

UART_HandleTypeDef huart6;
static void Uart6_Print(const char *s) {
  HAL_UART_Transmit(&huart6, (uint8_t*)s, strlen(s), HAL_MAX_DELAY);
}

static void Uart6_Println(const char *s) {
  HAL_UART_Transmit(&huart6, (uint8_t*)s, strlen(s), HAL_MAX_DELAY);
  const char newline[3] = "\r\n";
  HAL_UART_Transmit(&huart6, (uint8_t*)newline, 2, HAL_MAX_DELAY);
}

CAN_FilterTypeDef canfilterconfig;
CAN_HandleTypeDef lcan1;
//UART_HandleTypeDef huart6;
void SystemClock_Config(void);
static void MX_CAN1_Init(void);
void CAN_Error_Handler(void);
void HAL_CAN_NPInit(CAN_HandleTypeDef* hcan);
static void MX_USART6_UART_Init(void);

CAN_TxHeaderTypeDef TxHeader;
CAN_RxHeaderTypeDef RxHeader;
uint32_t TxMailbox0,TxMailbox1, msg_Count=0;
uint32_t now = 0, last_blink = 0, last_tx = 0;
volatile uint32_t tx_irq_count = 0, rx_irq_count = 0, rx_cb_count = 0, sce_irq_count = 0;
volatile bool rx_event = false;
volatile bool rx_print_pending = false;
volatile bool tx_response_pending = false; 
CAN_RxHeaderTypeDef lastRxHeader;

uint8_t TxData[8];
uint8_t RxData[8];
uint8_t motor_frame[8];

// CAN_TxHeaderTypeDef TxHeader;
// CAN_RxHeaderTypeDef RxHeader;
// uint32_t TxMailbox0;
// uint32_t TxMailbox1;
// uint32_t msg_count=0;
// uint32_t now = 0; 
// uint32_t last_blink = 0;
// uint32_t last_tx = 0;
// #ifdef DEBUG
// #define DBG(...)    printf(__VA_ARGS__);\
//                     printf("\n")
// #else
// #define DBG(...)
// #endif

// // Callback execution counters (safe for ISR)
// volatile uint32_t tx0_callback_count = 0;
// volatile uint32_t tx1_callback_count = 0;
// volatile uint32_t tx2_callback_count = 0;
// volatile uint32_t rx0_callback_count = 0;

void setup() {
    HAL_Init();
    
    // LED setup for debug - blink to show code is running
    __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIO_InitTypeDef led;
    led.Pin = GPIO_PIN_7;  // PB7 = debug LED
    led.Mode = GPIO_MODE_OUTPUT_PP;
    led.Pull = GPIO_NOPULL;
    led.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &led);
    
    // Blink 3 times to show we're alive
    for(int i=0; i<3; i++) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
        HAL_Delay(200);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);
        HAL_Delay(200);
    }
    
    delay(1000);
    // Initialize serial communication
    SystemClock_Config();
    HAL_CAN_NPInit(&lcan1);
  // Initialize USART6 (Cube-style UART) for debug output
  MX_USART6_UART_Init();
    delay(2000);
  Uart6_Println("serial is working");
    MX_CAN1_Init();
    Uart6_Print("HAL CAN state after init: ");
    {
      char buf[16];
      snprintf(buf, sizeof(buf), "%d", HAL_CAN_GetState(&lcan1));
      Uart6_Println(buf);
    }
    Uart6_Println("CAN init done :)");
    
  // Configure CAN filter - accept all IDs into FIFO0 (32-bit mask mode)
    canfilterconfig.FilterActivation = CAN_FILTER_ENABLE;
    canfilterconfig.FilterBank = 0;
    canfilterconfig.FilterFIFOAssignment = CAN_RX_FIFO0;
    //canfilterconfig.FilterIdHigh = 0x0000;
    canfilterconfig.FilterIdLow = 0x0000;
    // canfilterconfig.FilterMaskIdHigh = 0x0000;
    canfilterconfig.FilterMaskIdLow = 0x0000;
    canfilterconfig.FilterMode = CAN_FILTERMODE_IDMASK;
    canfilterconfig.FilterScale = CAN_FILTERSCALE_16BIT;
    canfilterconfig.SlaveStartFilterBank = 13; 

        HAL_StatusTypeDef ConfigResult = HAL_CAN_ConfigFilter(&lcan1, &canfilterconfig);
        if (ConfigResult != HAL_OK)
        {
        Uart6_Print("CAN Config Failed! Error code: ");
        {
          char buf[32];
          snprintf(buf, sizeof(buf), "%d", ConfigResult);
          Uart6_Println(buf);
        }
        Uart6_Print("CAN Error: ");
        {
          char buf[32];
          snprintf(buf, sizeof(buf), "0x%lX", HAL_CAN_GetError(&lcan1));
          Uart6_Println(buf);
        }
        delay(500);
        CAN_Error_Handler();
        }
        delay(200);

        // Debug: check CAN state right before starting
        {
          char buf[32];
          Uart6_Print("Before start - CAN MCR: 0x");
          snprintf(buf, sizeof(buf), "%lX", CAN1->MCR);
          Uart6_Println(buf);
          Uart6_Print("Before start - CAN MSR: 0x");
          snprintf(buf, sizeof(buf), "%lX", CAN1->MSR);
          Uart6_Println(buf);
        }

        HAL_StatusTypeDef StartResult = HAL_CAN_Start(&lcan1);
        if (StartResult != HAL_OK)
        {
        {
          char buf[32];
          Uart6_Print("CAN start Failed! Error code: ");
          snprintf(buf, sizeof(buf), "%d", StartResult);
          Uart6_Println(buf);
          Uart6_Print("CAN Error: ");
          snprintf(buf, sizeof(buf), "0x%lX", HAL_CAN_GetError(&lcan1));
          Uart6_Println(buf);
          Uart6_Print("After start - CAN MCR: 0x");
          snprintf(buf, sizeof(buf), "%lX", CAN1->MCR);
          Uart6_Println(buf);
          Uart6_Print("After start - CAN MSR: 0x");
          snprintf(buf, sizeof(buf), "%lX", CAN1->MSR);
          Uart6_Println(buf);
        }
        delay(500);
        CAN_Error_Handler();
    } else {
  Uart6_Println("CAN started successfully!");
    }


    delay(500);
    //*****************************************************Interrupts management *****************************************************
   
    HAL_CAN_ActivateNotification(
            &lcan1,
            CAN_IT_RX_FIFO0_MSG_PENDING
            );
    
   // MySerial.println("CAN notifications activated");

}
void HAL_CAN_NPInit(CAN_HandleTypeDef* hcan)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
    __HAL_RCC_CAN1_CLK_ENABLE();

    __HAL_RCC_GPIOD_CLK_ENABLE();
   // __HAL_RCC_USART6_CLK_ENABLE();
    __HAL_RCC_GPIOG_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    GPIO_InitStruct.Pin = GPIO_PIN_13;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = LL_GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = 0;  // Not used for input pin
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    /**CAN1 GPIO Configuration
    PD0     ------> CAN1_RX (AF9)
    PD1     ------> CAN1_TX (AF9)
    */
    GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF9_CAN1;  // CRITICAL: Must enable AF9 for CAN1
    HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);
      

    /**USART6 GPIO Configuration    
    PG9     ------> USART6_RX (AF8)
    PG14    ------> USART6_TX (AF8)
    */
    GPIO_InitStruct.Pin = GPIO_PIN_9|GPIO_PIN_14;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF8_USART6;
    HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);
  


    /* CAN1 interrupt Init */
    // NOTE: TX interrupt disabled - causes interrupt storm in loopback mode
    HAL_NVIC_SetPriority(CAN1_TX_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(CAN1_TX_IRQn);
    HAL_NVIC_SetPriority(CAN1_RX0_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(CAN1_RX0_IRQn);
    HAL_NVIC_SetPriority(CAN1_RX1_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(CAN1_RX1_IRQn);
    HAL_NVIC_SetPriority(CAN1_SCE_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(CAN1_SCE_IRQn);
}

// HAL UART MSP Init - enables UART6 clock and configures GPIO for UART6
extern "C" void HAL_UART_MspInit(UART_HandleTypeDef* huart)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(huart->Instance==USART6)
  {
    /* Peripheral clock enable */
    __HAL_RCC_USART6_CLK_ENABLE();
  
    __HAL_RCC_GPIOG_CLK_ENABLE();
    /**USART6 GPIO Configuration    
    PG9     ------> USART6_RX (AF8)
    PG14    ------> USART6_TX (AF8)
    */
    GPIO_InitStruct.Pin = GPIO_PIN_9|GPIO_PIN_14;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF8_USART6;
    HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);
  }
}

static void MX_USART6_UART_Init(void)
{
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 115200;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
}
static void MX_CAN1_Init(void)
{
  Uart6_Println("CAN init Starting......");
    {
      char buf[32];
      Uart6_Print("RCC->APB1ENR: 0x");
      snprintf(buf, sizeof(buf), "%lX", RCC->APB1ENR);
      Uart6_Println(buf);
      if (RCC->APB1ENR & RCC_APB1ENR_CAN1EN) {
        Uart6_Println("CAN1 clock ENABLED in RCC");
      } else {
        Uart6_Println("CAN1 clock NOT enabled in RCC");
      }
    }

    lcan1.Instance = CAN1;
    lcan1.Init.Prescaler = 3;  // Prescaler for 42 MHz APB1 clock
    lcan1.Init.Mode = CAN_MODE_NORMAL;  // Normal mode
    lcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
    lcan1.Init.TimeSeg1 = CAN_BS1_7TQ;  // Sample point at ~79%
    lcan1.Init.TimeSeg2 = CAN_BS2_6TQ;   // Total: 1 + 10 + 3 = 14 TQ
    lcan1.Init.TimeTriggeredMode = DISABLE;
    lcan1.Init.AutoBusOff = DISABLE;
    lcan1.Init.AutoWakeUp = DISABLE;
    lcan1.Init.AutoRetransmission = ENABLE;  // Match typical CubeMX config
    lcan1.Init.ReceiveFifoLocked = DISABLE;
    lcan1.Init.TransmitFifoPriority = DISABLE;
  
  Uart6_Println("Calling HAL_CAN_Init...");
  HAL_StatusTypeDef initResult = HAL_CAN_Init(&lcan1);
  if (initResult != HAL_OK)
  {
    char buf[32];
    Uart6_Print("CAN init Failed! Error code: ");
    snprintf(buf, sizeof(buf), "%d", initResult);
    Uart6_Println(buf);
    Uart6_Print("CAN Error: ");
    snprintf(buf, sizeof(buf), "0x%lX", HAL_CAN_GetError(&lcan1));
    Uart6_Println(buf);
    delay(500);
    CAN_Error_Handler();
  }
  Uart6_Println("CAN init SUCCESS!");
  


}
void CAN_Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
    Uart6_Println("In the error loop");
  }

}

static inline void pack_u8(uint8_t *buf, uint8_t offset, uint8_t val) {
    buf[offset] = val;
}

static inline void pack_u16(uint8_t *buf, uint8_t offset, uint16_t val) {
    buf[offset    ] = (val >> 8) & 0xFF;   // high byte
    buf[offset + 1] =  val       & 0xFF;   // low byte
}

// Pack a uint32_t into 4 bytes at offset (big-endian)
static inline void pack_u32(uint8_t *buf, uint8_t offset, uint32_t val) {
    buf[offset    ] = (val >> 24) & 0xFF;
    buf[offset + 1] = (val >> 16) & 0xFF;
    buf[offset + 2] = (val >>  8) & 0xFF;
    buf[offset + 3] =  val        & 0xFF;
}

static inline uint8_t* motor_para_frame(){
    motor_frame[0] = 0x01;                    // frame index (1 byte)
    uint16_t steps = 60000;   
    uint8_t status=  HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13 );    // steps     → bytes[1-2]
    pack_u16(motor_frame, 1, 60000);          // velocity  → bytes[1-2]
    pack_u8(motor_frame, 3, status);            // torque    → bytes[3-4]
    pack_u8 (motor_frame, 4, 85);             // temp      → byte[5]
    pack_u16(motor_frame, 5, 10);
    //Uart6_Print("STATUS:  ");
    return motor_frame;
}

//*************************************************RX CALLBACKS***********************************************
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
  if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &lastRxHeader, RxData) == HAL_OK) {
    msg_Count++;
    // Convention: CANID_1 with byte[0]=0x01 means "I am requesting data from CANID_0"
    if (lastRxHeader.StdId == CANID_1 && RxData[0] == 0x01) {
      tx_response_pending = true;  // Signal Device A (CANID_0) to send its data
    }
    rx_print_pending = true;
  }
}

void SystemClock_Config(void)

{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 84;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

void loop() {
    now = HAL_GetTick();
    if (rx_print_pending) {
        rx_print_pending = false;
        char buffer[128];
        if (lastRxHeader.StdId == CANID_1) {
        //This is a REQUEST frame from Device B
            // snprintf(buffer, sizeof(buffer),
            //     "RX #%lu [REQUEST from rCANID_1]: id=0x%03lx dlc=%lu cmd=0x%02X",
            //     msg_Count, lastRxHeader.StdId, lastRxHeader.DLC, RxData[0]);
        } else {
        // This is a DATA RESPONSE from Device A
            snprintf(buffer, sizeof(buffer),
                "RX #%lu [DATA from CANID_0]:    id=0x%03lx dlc=%lu data=%02X %02X %02X %02X",
                msg_Count, lastRxHeader.StdId, lastRxHeader.DLC,
                RxData[0], RxData[1], RxData[2], RxData[3]);
            }
        //Uart6_Println(buffer);
        
        }
  // Send once per 0.5 ecs
  if (now - last_tx >= 50) {
    if (tx_response_pending) {
        tx_response_pending = false;
        //Uart6_Println("=== [CANID_0] Sending DATA RESPONSE ===");
        uint8_t *reqData = motor_para_frame();
        TxHeader.DLC = 8;
        TxHeader.ExtId = 0;
        TxHeader.IDE = CAN_ID_STD;
        TxHeader.RTR = CAN_RTR_DATA;
        TxHeader.StdId = CANID_0;       // Sent by Device A
        TxHeader.TransmitGlobalTime = DISABLE;
        if (HAL_CAN_AddTxMessage(&lcan1, &TxHeader, reqData, &TxMailbox1) != HAL_OK) {
        char buf[64];
            Uart6_Println("RESPONSE TX FAILED");
            snprintf(buf, sizeof(buf), "CAN Error: 0x%08lX", HAL_CAN_GetError(&lcan1));
            Uart6_Println(buf);
            }
        }
      last_tx = now;
    }
}


// CAN Interrupt Handlers - Required for callbacks to work
extern "C" void CAN1_TX_IRQHandler(void)
{
    // Disabled to prevent interrupt storm in loopback mode
    // Clear any pending TX interrupt flags manually
    if (CAN1->TSR & (CAN_TSR_RQCP0 | CAN_TSR_RQCP1 | CAN_TSR_RQCP2)) {
        CAN1->TSR |= (CAN_TSR_RQCP0 | CAN_TSR_RQCP1 | CAN_TSR_RQCP2);  // Clear flags
    }
    // Do NOT call HAL_CAN_IRQHandler - causes storm
    // HAL_CAN_IRQHandler(&lcan1);
}

extern "C" void CAN1_RX0_IRQHandler(void)
{
    HAL_CAN_IRQHandler(&lcan1);
}

extern "C" void CAN1_RX1_IRQHandler(void)
{
    HAL_CAN_IRQHandler(&lcan1);
}

extern "C" void CAN1_SCE_IRQHandler(void)
{
    HAL_CAN_IRQHandler(&lcan1);
}
