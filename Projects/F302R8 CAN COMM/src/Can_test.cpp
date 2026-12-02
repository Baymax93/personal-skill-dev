#include <Arduino.h>
//#include "stm32f4xx_hal_can.h"
#include <stdint.h>
#define CANID_0 0x5FC
#define CANID_1 0x5FD
#define CANID_2 0x5FE
#define CAN_RX_ID 0x5FC
#define CAN_RX_Mask 0x7FC
#ifndef ADC_H
#define ADC_H
void initADC7();
#endif
#include <TMCStepper.h>
#include <SPI.h>
#include <Wire.h>
#include <PID_v1.h>
#define SERIAL_TX_PIN PA9
#define SERIAL_RX_PIN PA10
HardwareSerial MySerial(SERIAL_RX_PIN, SERIAL_TX_PIN);

// TMC5160 Configuration 
#define R_SENSE 0.075f//0.11f
#define DRIVER_ADDRESS 0b00 // Address pins set to GND
#define EN_PIN           PC8  // Enable pin for the stepper driver
#define CS_PIN           PC9 // Chip select
#define SW_MOSI          PB15 // Software Master Out Slave In (MOSI)
#define SW_MISO          PB14 // Software Master In Slave Out (MISO)
#define SW_SCK           PB13 // Software Slave Clock (SCK)
//#define STEP_PIN         PF13 // Step pin for the stepper driver
//#define DIR_PIN          PF12 // Direction pin for the stepper driver

TMC5160Stepper driver(CS_PIN, R_SENSE, SW_MOSI, SW_MISO, SW_SCK);


bool dir = true;

UART_HandleTypeDef hUart1;

static void Uart1_Print(const char *s) {
  HAL_UART_Transmit(&hUart1, (uint8_t*)s, strlen(s), HAL_MAX_DELAY);
}

static void Uart1_Println(const char *s) {
  HAL_UART_Transmit(&hUart1, (uint8_t*)s, strlen(s), HAL_MAX_DELAY);
  const char newline[3] = "\r\n";
  HAL_UART_Transmit(&hUart1, (uint8_t*)newline, 2, HAL_MAX_DELAY);
  
}


CAN_FilterTypeDef canfilterconfig;
CAN_HandleTypeDef lcan1;

void SystemClock_Config(void);
static void MX_CAN1_Init(void);
void CAN_Error_Handler(void);
void HAL_CAN_NPInit(CAN_HandleTypeDef* hcan);
static void MX_USART1_UART_Init(void);
void Move_ABS(int32_t pos,int32_t Velocity);
void Move_vel(uint16_t vel);
void Move_REL(int32_t pos, int32_t Velocity); 

CAN_TxHeaderTypeDef TxHeader;
//CAN_RxHeaderTypeDef RxHeader;
uint32_t TxMailbox0,TxMailbox1, msg_Count=0;
uint32_t now = 0, last_blink = 0, last_tx = 0, last_irq_report = 0;
volatile uint32_t tx_irq_count = 0, rx_irq_count = 0, rx_cb_count = 0, sce_irq_count = 0;
volatile bool rx_event = false;
volatile bool rx_print_pending = false;
volatile bool tx_response_pending = false;  // Set when CANID_1 request is received
CAN_RxHeaderTypeDef lastRxHeader;
//uint8_t lastRxData[8];

uint8_t TxData[8];
uint8_t RxData[8];
enum MotorMode {Position_mode = 0, Velocity_mode = 1};

void setup() {
  HAL_Init();
  MX_USART1_UART_Init();
  SystemClock_Config();
  HAL_CAN_NPInit(&lcan1);
  delay(1000);
  MX_CAN1_Init();
  SPI.begin();
  driver.begin();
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
    char buf[32];
    snprintf(buf, sizeof(buf), "%d", ConfigResult);
    Uart1_Println(buf);
    Uart1_Print("CAN Error: ");
    snprintf(buf, sizeof(buf), "0x%lX", HAL_CAN_GetError(&lcan1));
    Uart1_Println(buf);
    delay(500);
    CAN_Error_Handler();
  }
  delay(200);
  HAL_StatusTypeDef StartResult = HAL_CAN_Start(&lcan1);
  if (StartResult != HAL_OK)
  {
    char buf[32];
    Uart1_Print("CAN start Failed! Error code: ");
    snprintf(buf, sizeof(buf), "%d", StartResult);
    Uart1_Println(buf);
    Uart1_Print("CAN Error: ");
    snprintf(buf, sizeof(buf), "0x%lX", HAL_CAN_GetError(&lcan1));
    Uart1_Println(buf);
    Uart1_Print("After start - CAN MCR: 0x");
    snprintf(buf, sizeof(buf), "%lX", CAN->MCR);
    Uart1_Println(buf);
    Uart1_Print("After start - CAN MSR: 0x");
    snprintf(buf, sizeof(buf), "%lX", CAN->MSR);
    Uart1_Println(buf);
    delay(500);
    CAN_Error_Handler();
  } else Uart1_Println("CAN started successfully!");
  delay(500);
  //*****************************************************Interrupts management *****************************************************
  HAL_CAN_ActivateNotification(
    &lcan1,
    CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_TX_MAILBOX_EMPTY
    );

  // Enable TX mailbox empty interrupt
  CAN->IER |= CAN_IER_TMEIE;
  if (NVIC_GetEnableIRQ(USB_HP_CAN_TX_IRQn)) {
      Uart1_Println("NVIC: CAN_TX enabled");
    } else {
      Uart1_Println("NVIC: CAN_TX DISABLED!");
    }
    if (NVIC_GetEnableIRQ(USB_LP_CAN_RX0_IRQn)) {
      Uart1_Println("NVIC: CAN_RX0 enabled");
    } else {
      Uart1_Println("NVIC: CAN_RX0 DISABLED!");
    }
  
  Uart1_Println("CAN RX notifications activated");

  driver.a1(5000);
  driver.v1(10000);
  driver.AMAX(8000);
  driver.DMAX(8000);
  driver.d1(5000);
  driver.microsteps(128);
  // driver.intpol(true);
  driver.rms_current(200);
  driver.ihold(10);
  //driver.pwm_autoscale(false);
  driver.en_pwm_mode(true);
  driver.toff(3);
  pinMode(EN_PIN, OUTPUT);
  digitalWrite(EN_PIN, LOW);
  driver.shaft(true);
}

void HAL_CAN_NPInit(CAN_HandleTypeDef* hcan)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  __HAL_RCC_CAN1_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_USART1_CLK_ENABLE();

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
    
// USART clock can be removed because MX_USART1_UART_Init for UART will enable it, 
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


  // CAN NVIC configuration for interrupts
  HAL_NVIC_SetPriority(USB_HP_CAN_TX_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(USB_HP_CAN_TX_IRQn);
  HAL_NVIC_SetPriority(USB_LP_CAN_RX0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(USB_LP_CAN_RX0_IRQn);
  HAL_NVIC_SetPriority(CAN_SCE_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(CAN_SCE_IRQn);

}

// HAL UART MSP Init - enables Uart1 clock and configures GPIO for Uart1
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

static void MX_USART1_UART_Init(void)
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

static void MX_CAN1_Init(void)
{
  Uart1_Println("CAN init Starting......");
  
  char buf[32];
  Uart1_Print("RCC->APB1ENR: 0x");
  snprintf(buf, sizeof(buf), "%lX", RCC->APB1ENR);
  Uart1_Println(buf);
  if (RCC->APB1ENR & RCC_APB1ENR_CANEN) Uart1_Println("CAN clock ENABLED in RCC");
  else Uart1_Println("CAN clock NOT enabled in RCC");
  lcan1.Instance = CAN;
  lcan1.Init.Prescaler = 2;  // Prescaler for 36 MHz APB1 clock
  lcan1.Init.Mode = CAN_MODE_NORMAL;  // Normal mode - receive external frames
  lcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  lcan1.Init.TimeSeg1 = CAN_BS1_2TQ;  // Sample point at ~79%
  lcan1.Init.TimeSeg2 = CAN_BS2_5TQ;   // Total: 1 + 10 + 3 = 14 TQ
  lcan1.Init.TimeTriggeredMode = DISABLE;
  lcan1.Init.AutoBusOff = DISABLE;
  lcan1.Init.AutoWakeUp = DISABLE;
  lcan1.Init.AutoRetransmission = ENABLE;  // Match typical CubeMX config 
  lcan1.Init.ReceiveFifoLocked = DISABLE;
  lcan1.Init.TransmitFifoPriority = DISABLE;
  
  Uart1_Println("Calling HAL_CAN_Init...");
  HAL_StatusTypeDef initResult = HAL_CAN_Init(&lcan1);
  if (initResult != HAL_OK)
  {
    char buf[32];
    Uart1_Print("CAN init Failed! Error code: ");
    snprintf(buf, sizeof(buf), "%d", initResult);
   Uart1_Println(buf);
    Uart1_Print("CAN Error: ");
    snprintf(buf, sizeof(buf), "0x%lX", HAL_CAN_GetError(&lcan1));
   Uart1_Println(buf);
    delay(500);
    CAN_Error_Handler();
  }
 Uart1_Println("CAN init SUCCESS!");

}
void CAN_Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
   Uart1_Println("In the error loop");
  }

}

static inline uint8_t unpack_u8(const uint8_t *buf, uint8_t offset) {
  return buf[offset];
}

static inline uint16_t unpack_u16(const uint8_t *buf, uint8_t offset) {
  return ((uint16_t)buf[offset] << 8) | buf[offset + 1];
}

static inline uint32_t unpack_u32(const uint8_t *buf, uint8_t offset) {
  return ((uint32_t)buf[offset    ] << 24) |
          ((uint32_t)buf[offset + 1] << 16) |
          ((uint32_t)buf[offset + 2] <<  8) |
          (uint32_t)buf[offset + 3];
}

static inline uint16_t* motor_parameters(uint8_t RxData[])
{
  static uint16_t params[5];
  params[0] = unpack_u8 (RxData, 0);   // frameIdx
  params[1] = unpack_u16(RxData, 1);   // velocity
  params[2] = unpack_u8(RxData, 3);   // torque
  params[3] = unpack_u8 (RxData, 4);   // temp
  params[4] = unpack_u16(RxData, 5);   // current
  return params;
}

//*************************************************TX CALLBACKS***********************************************

//*************************************************RX CALLBACKS***********************************************
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
  if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &lastRxHeader, RxData) == HAL_OK) {
    msg_Count++;
    if (lastRxHeader.StdId == CANID_1 && RxData[0] == 0x01) {
      tx_response_pending = true;  
    }
    rx_print_pending = true;
  }
}

void SystemClock_Config(void)
{
  Uart1_Println("Clock config !");
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};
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

void loop() {
  now = HAL_GetTick();

  if (rx_print_pending & lastRxHeader.StdId == CANID_0) {
    rx_print_pending = false;
   // char buffer[128];
    uint16_t* motor_para = motor_parameters(RxData);
    /*snprintf(buffer, sizeof(buffer),
              "RX #%lu [MOTOR DATA] vel=%u status=%u temp=%u current=%u",
              msg_Count,
              motor_para[1],   
              motor_para[2],  
              motor_para[3],   
              motor_para[4]);  */
    if (motor_para[2] == 1) {
       Uart1_Println("in the loop.");
      //uint16_t pos = motor_para[1] ;  
      Move_REL(static_cast<int32_t>(motor_para[1])/5,20000);
    }
    //Uart1_Println(buffer);  
  }

  if (now - last_tx >= 200) {
   // Uart1_Println("=== [CANID_1] Sending REQUEST ===");
    uint8_t reqDatat[1] = { 0x01 };  
    TxHeader.DLC = 1;
    TxHeader.ExtId = 0;
    TxHeader.IDE = CAN_ID_STD;
    TxHeader.RTR = CAN_RTR_DATA;    
    TxHeader.StdId = CANID_1;       // Sent by Device B
    TxHeader.TransmitGlobalTime = DISABLE;
    if (HAL_CAN_AddTxMessage(&lcan1, &TxHeader, reqDatat, &TxMailbox0) != HAL_OK) {
      char buf[64];
      Uart1_Println("REQUEST TX FAILED");
      snprintf(buf, sizeof(buf), "CAN Error: 0x%08lX", HAL_CAN_GetError(&lcan1));
      Uart1_Println(buf);
    }
    last_tx = now;
  }
}

// CAN Interrupt Handlers - Required for callbacks to work
extern "C" void USB_HP_CAN_TX_IRQHandler(void)
{
  tx_irq_count++;
  // Disabled to prevent interrupt storm in loopback mode
  // Clear any pending TX interrupt flags manually
  if (CAN->TSR & (CAN_TSR_RQCP0 | CAN_TSR_RQCP1 | CAN_TSR_RQCP2)) {
      CAN->TSR |= (CAN_TSR_RQCP0 | CAN_TSR_RQCP1 | CAN_TSR_RQCP2);  // Clear flags
  }
  // HAL_CAN_IRQHandler(&lcan1);
}

extern "C" void USB_LP_CAN_RX0_IRQHandler(void)
{
  rx_irq_count++;
  HAL_CAN_IRQHandler(&lcan1);
}

extern "C" void CAN_SCE_IRQHandler(void)
{
  sce_irq_count++;
  HAL_CAN_IRQHandler(&lcan1);
}

void Move_vel (uint16_t vel) {
  driver.RAMPMODE(Velocity_mode);
  driver.VMAX(vel);
}

void Move_ABS (int32_t pos, int32_t Velocity) {
  //int32_t target_pos = pos;
  driver.VSTART((Velocity/2.5)>=200?Velocity/2.5:200);
  driver.VSTOP((Velocity/2)>=200?Velocity/2:200);
  driver.RAMPMODE(Position_mode);
  driver.VMAX(Velocity);          // much higher top speed for position moves
  driver.XTARGET(pos);
  while (!(driver.XACTUAL() ==pos)) {
   Uart1_Println("Target position not reached!");
   char buf[32];
   snprintf(buf, sizeof(buf), "Current pos: %ld", driver.XACTUAL());
   Uart1_Println(buf);
   delay(500); 
  }
  Uart1_Println( "reached!");
}

void Move_REL(int32_t posi, int32_t Velocity)
{
  posi+=static_cast<int32_t>(driver.XACTUAL());
  char buf[32];
  snprintf(buf, sizeof(buf), " Requested Posi: %ld", posi);
  Uart1_Println(buf);
  Move_ABS(posi,Velocity);
}

/*{
    char buf[64];
    snprintf(buf, sizeof(buf), "CAN->IER: 0x%08lX", CAN->IER);
    Uart1_Println(buf);
    snprintf(buf, sizeof(buf), "CAN->RF0R: 0x%08lX", CAN->RF0R);
    Uart1_Println(buf);
    if (CAN->IER & CAN_IER_FMPIE0) {
      Uart1_Println("FMPIE0 bit SET (RX FIFO0 interrupt enabled)");
    } else {
      Uart1_Println("FMPIE0 bit NOT SET - RX interrupts disabled!");
    }
    
    // Check NVIC
    if (NVIC_GetEnableIRQ(USB_HP_CAN_TX_IRQn)) {
      Uart1_Println("NVIC: CAN_TX enabled");
    } else {
      Uart1_Println("NVIC: CAN_TX DISABLED!");
    }
    if (NVIC_GetEnableIRQ(USB_LP_CAN_RX0_IRQn)) {
      Uart1_Println("NVIC: CAN_RX0 enabled");
    } else {
      Uart1_Println("NVIC: CAN_RX0 DISABLED!");
    }
  }*/