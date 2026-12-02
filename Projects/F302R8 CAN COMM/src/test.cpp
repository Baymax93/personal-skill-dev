#include <Arduino.h>
//#include "stm32f4xx_hal_can.h"
#include <stdint.h>
#define SERIAL_TX_PIN PA9
#define SERIAL_RX_PIN PA10
HardwareSerial MySerial(SERIAL_RX_PIN, SERIAL_TX_PIN);

void setup() {
    // Initialize USART2 BEFORE any MySerial.print/Println calls
    MySerial.begin(115200);
    delay(100);  // Give serial time to initialize
    
    MySerial.println("=== Test CPP File Included ===");
    MySerial.println("Serial initialized at 115200 baud");
}
void loop() {
    MySerial.println("In test.cpp loop()");
    delay(2000);
}