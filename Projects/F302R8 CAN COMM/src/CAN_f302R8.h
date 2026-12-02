#ifndef CAN_f302R8_H
#define CAN_f302R8_H

#include <TMCStepper.h> 
#include <Arduino.h>
#include <SPI.h>
#include <stdint.h>
#include <PID_v1.h>
#ifndef ADC_H
#define ADC_H
void initADC7();
#endif


class Can_com {
  public:
    uint32_t msg_Count=0;
    uint32_t now = 0, last_blink = 0, last_tx = 0, last_irq_report = 0;
    volatile uint32_t tx_irq_count = 0, rx_irq_count = 0, rx_cb_count = 0, sce_irq_count = 0;
    volatile bool rx_event = false;
    volatile bool rx_print_pending = false;
    volatile bool tx_response_pending = false; 
    Can_com() {}
    void initCAN();
    static void Uart1_Flush(void);
    static void Uart1_Print(const char *s);
    static void Uart1_Println(const char *s);
    void HAL_CAN_NPInit(CAN_HandleTypeDef* hcan);
    void MX_USART1_UART_Init(void);
    static void MX_CAN1_Init(CAN_HandleTypeDef*hcan);
    void SystemClock_Config(void);
    void Can_cofig_filter(CAN_HandleTypeDef* hcan,CAN_FilterTypeDef *sFilterConfig);
    void Print_status(void);
    void CAN_Error_Handler(void);
    static inline uint8_t unpack_u8(const uint8_t *buf, uint8_t offset);
    static inline uint16_t unpack_u16(const uint8_t *buf, uint8_t offset);
    static inline uint32_t unpack_u32(const uint8_t *buf, uint8_t offset);
    static uint16_t* motor_parameters(uint8_t RxData[]);

};
extern "C" void USB_HP_CAN_TX_IRQHandler(void);
extern "C" void USB_LP_CAN_RX0_IRQHandler(void);
extern "C" void CAN_SCE_IRQHandler(void);
//void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan);
#endif