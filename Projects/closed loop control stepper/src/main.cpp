
#include <TMCStepper.h>
#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include "AS5600.h"
#include <PID_v1.h>
extern I2C_HandleTypeDef hi2c2;
//#include <SpeedyStepper.h>

// Define your custom Serial pins
#define SERIAL_TX_PIN PG14
#define SERIAL_RX_PIN PG9

// Create a HardwareSerial instance for your custom pins
HardwareSerial MySerial(SERIAL_RX_PIN, SERIAL_TX_PIN);
AS5600 as5600;
 //TwoWire Wire2(PF1, PF0);
 float angle = 0;
void setup()
{
  MySerial.begin(115200);
  MySerial.println(__FILE__);
  MySerial.print("AS5600_LIB_VERSION: ");
  MySerial.println(AS5600_LIB_VERSION);

 
  Wire.begin((uint32_t)PB9, (uint32_t)PB8);
  // as5600.begin(PG2);  //  set direction pin.
  // as5600.setAddress(0x40);
 // as5600.setDirection(AS5600_CLOCK_WISE);  // default, just be explicit.

   MySerial.println(as5600.getAddress());
   int b = as5600.isConnected();
   MySerial.print("Connect: ");
   MySerial.println(b);
  delay(1000);
  
}
void loop() {
  byte error, address;
  int nDevices;

   static uint32_t lastTime = 0;

  //  set initial position
  as5600.getCumulativePosition();
 angle = as5600.readAngle() * (360.0 / 4096.0);
  //  update every 100 ms
  //  should be enough up to ~200 RPM
  if (millis() - lastTime >= 100)
  {
    lastTime = millis();
    MySerial.print(as5600.getCumulativePosition());
    MySerial.print("\t");
    MySerial.print(angle);
    MySerial.print("\t");
    MySerial.println(as5600.getRevolutions());
  }

  //  just to show how reset can be used
  if (as5600.getRevolutions() >= 10)
  {
    as5600.resetPosition();
  }

  
}
/* TMC5160 Configuration 
#define R_SENSE 0.075f//0.11f
#define DRIVER_ADDRESS 0b00 // Address pins set to GND
#define EN_PIN           PF14  // Enable pin for the stepper driver
#define CS_PIN           PF12 // Chip select
#define SW_MOSI          PA7 // Software Master Out Slave In (MOSI)
#define SW_MISO          PA6 // Software Master In Slave Out (MISO)
#define SW_SCK           PA5 // Software Slave Clock (SCK)
#define STEP_PIN         PF13 // Step pin for the stepper driver
//#define DIR_PIN          PF12 // Direction pin for the stepper driver

// Create an instance of the TMC5160 driver
TMC5160Stepper driver(CS_PIN, R_SENSE, SW_MOSI, SW_MISO, SW_SCK);

//TMC5160Stepper driver = TMC5160Stepper(CS_PIN, R_SENSE, SW_MOSI, SW_MISO, SW_SCK);

bool dir = true;
//SpeedyStepper stepper;

void setup() {
  SPI.begin();
  driver.begin();
  driver.VMAX(1000);
  driver.microsteps(256);
 // driver.intpol(true);
  driver.rms_current(200); // 1000 mA
  driver.ihold(10);
  //driver.pwm_autoscale(false);
  driver.en_pwm_mode(true);
  driver.toff(3);
  pinMode(EN_PIN, OUTPUT);
  pinMode(16, OUTPUT);
  digitalWrite(EN_PIN, LOW);
  pinMode(STEP_PIN, OUTPUT);
  //bool shaft = true;
  driver.shaft(true);
  //driver.a1(1000);
  //driver.v1(50000);
  driver.AMAX(500);
  //driver.VMAX(200000);
  //driver.d1(1400);
  driver.DMAX(700);
  driver.VSTOP(10);
  driver.RAMPMODE(1);
  //driver.XTARGET(51200);
}
*/
//void loop() {
  /*digitalWrite(PB0, HIGH);   
  delay(1000);
  driver.XTARGET(51200);
  delay(3000);
  digitalWrite(PB0, LOW);   
  delay(1000);
  delay(1000);*/
  /*
  digitalWrite(16, HIGH);   
  delay(1000);
  driver.VMAX(200 * 256);
  delay(5000);
  driver.VMAX(0);
  digitalWrite(16, LOW);   
  delay(1000);
/*
  // Run 5000 steps and switch direction in software
  //for (uint16_t i = 100000; i>0; i--) {
    digitalWrite(STEP_PIN, HIGH);
    delayMicroseconds(5);
    digitalWrite(STEP_PIN, LOW);
    delayMicroseconds(5);
  //}
 */

  //shaft = !shaft;
 
  /*digitalWrite(PB0, HIGH);   
  delay(1000);
  digitalWrite(PB0, LOW);   
  delay(1000);  */        
//} 


//***************************************************************************************************************************************************//
//***************************************************************************************************************************************************//
//CLOCK CONFIGURATION CODE WE ARE USING STM32F446ZETX OCTOPUS BOARD THIS RUNS AT 180 THE CODE CONFIGURE THE CLOCK TO 180MHZ
//***************************************************************************************************************************************************//
//***************************************************************************************************************************************************//
