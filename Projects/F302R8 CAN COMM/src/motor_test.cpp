
#include <TMCStepper.h>
#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <PID_v1.h>
// #define SERIAL_TX_PIN PA9
// #define SERIAL_RX_PIN PA10
// HardwareSerial Serial(SERIAL_RX_PIN, SERIAL_TX_PIN);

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

// Create an instance of the TMC5160 driver
TMC5160Stepper driver(CS_PIN, R_SENSE, SW_MOSI, SW_MISO, SW_SCK);

//TMC5160Stepper driver = TMC5160Stepper(CS_PIN, R_SENSE, SW_MOSI, SW_MISO, SW_SCK);

bool dir = true;
//SpeedyStepper stepper;

// Set to 1 to command XTARGET after enabling (Test 2); 0 = enable only (Test 1)
#define RUN_MOTION_TEST 0

void readGstatStatus(bool clearFlags) {
  GSTAT_t status;
  status.sr = driver.GSTAT();

  Serial.print("GSTAT raw: 0x");
  Serial.println(status.sr, HEX);

  if (status.reset) {
    Serial.println("GSTAT: reset flag set");
  }
  if (status.drv_err) {
    Serial.println("GSTAT: driver error flag set");
  }
  if (status.uv_cp) {
    Serial.println("GSTAT: undervoltage on charge pump flag set");
  }

  if (clearFlags) {
    driver.GSTAT(0b111);
    Serial.println("GSTAT flags cleared");
  }
}

void readDrvStatus() {
  TMC2130_n::DRV_STATUS_t status;
  status.sr = driver.DRV_STATUS();

  Serial.print("DRV_STATUS raw: 0x");
  Serial.println(status.sr, HEX);

  Serial.print("SG_RESULT: ");
  Serial.println(status.sg_result);
  Serial.print("CS_ACTUAL: ");
  Serial.println(status.cs_actual);

  if (status.stallGuard) Serial.println("DRV_STATUS: stallGuard triggered");
  if (status.ot)        Serial.println("DRV_STATUS: overtemp");
  if (status.otpw)      Serial.println("DRV_STATUS: overtemp warning");
  if (status.s2ga)      Serial.println("DRV_STATUS: short to ground A");
  if (status.s2gb)      Serial.println("DRV_STATUS: short to ground B");
  if (status.ola)       Serial.println("DRV_STATUS: open load A");
  if (status.olb)       Serial.println("DRV_STATUS: open load B");
  if (status.stst)      Serial.println("DRV_STATUS: standstill");
}

void readIoinStatus() {
  TMC5130_n::IOIN_t status;
  status.sr = driver.IOIN();

  Serial.print("IOIN raw: 0x");
  Serial.println(status.sr, HEX);

  if (status.refl_step) Serial.println("IOIN: refl_step high");
  if (status.refr_dir)  Serial.println("IOIN: refr_dir high");
  if (status.encb_dcen_cfg4) Serial.println("IOIN: encb_dcen_cfg4 high");
  if (status.enca_dcin_cfg5) Serial.println("IOIN: enca_dcin_cfg5 high");
  if (status.drv_enn_cfg6)   Serial.println("IOIN: drv_enn_cfg6 high");
  if (status.enc_n_dco)       Serial.println("IOIN: enc_n_dco high");
  if (status.sd_mode)         Serial.println("IOIN: sd_mode high");
  if (status.swcomp_in)       Serial.println("IOIN: swcomp_in high");
}

void readMotionRegisters() {
  Serial.print("RAMPMODE: ");
  Serial.println(driver.RAMPMODE());
  Serial.print("VMAX: ");
  Serial.println(driver.VMAX());
  Serial.print("AMAX: ");
  Serial.println(driver.AMAX());
  Serial.print("XTARGET: ");
  Serial.println(driver.XTARGET());
  Serial.print("XACTUAL: ");
  Serial.println(driver.XACTUAL());
  Serial.print("VACTUAL: ");
  Serial.println(driver.VACTUAL());
  Serial.print("Toff: ");
  Serial.println(driver.toff());
  Serial.print("CHOPCONF1=0x");
  Serial.println(driver.CHOPCONF(), HEX);
  delay(10);
  Serial.print("CHOPCONF2=0x");
  Serial.println(driver.CHOPCONF(), HEX);
  Serial.print("GCONF=0x");
  Serial.println(driver.GCONF(), HEX);
  Serial.print("PWMCONF=0x");
  Serial.println(driver.PWMCONF(), HEX);
}

void setup() {
  Serial.begin(115200);
  delay(100);
  driver.begin();
  readGstatStatus(false);
  readDrvStatus();
  readIoinStatus();
  
  pinMode(EN_PIN, OUTPUT);
  digitalWrite(EN_PIN, HIGH);
 // pinMode(PB13, OUTPUT);
  driver.VSTART(1);
  driver.a1(5000);
  driver.v1(100000);
  driver.rms_current(500); // or 1000
  driver.ihold(8);
  driver.iholddelay(6);
  driver.irun(20);
  driver.AMAX(8000);
  driver.VMAX(100000);          // much higher top speed
  driver.DMAX(8000);
  driver.d1(5000);
  driver.VSTOP(10);
  driver.microsteps(256);
  //driver.tpfd(0);
 // driver.intpol(true);
  // driver.rms_current(200); // 1000 mA
  // driver.ihold(10);

  readMotionRegisters();
  Serial.print("IRUN: ");
  Serial.println(driver.irun());
  Serial.print("IHOLD: ");
  Serial.println(driver.ihold());
  //driver.pwm_autoscale(false);
  //driver.en_pwm_mode(true);

  delay(10);
  driver.GCONF(0);
  driver.toff(3);
  Serial.print("GCONF after RESET=");
  Serial.println(driver.GCONF(), HEX);
  Serial.print("TOFF=");
  Serial.println(driver.toff());
  driver.CHOPCONF(0x10408153UL);
  Serial.print(" Out loop After the write CHOPCONF=0x");
  Serial.println(driver.CHOPCONF(), HEX);
  driver.shaft(true);

  // Clear GSTAT once, right before enabling
  readGstatStatus(true);
  digitalWrite(EN_PIN, LOW);
  Serial.print("GSTAT after ENABLE: 0x");
  Serial.println(driver.GSTAT(), HEX);

  delay(2000);
  driver.RAMPMODE(0);
  driver.XACTUAL(0);
  driver.XTARGET(100000);

}



void Move_vel (uint32_t vel) {
  driver.RAMPMODE(1);
  driver.VMAX(vel);
}
void Move_pos (uint32_t pos) {
  driver.RAMPMODE(0);
  driver.XTARGET(pos);
}
void loop() {
  // Read-only diagnostics: no register writes, GSTAT is not cleared
  uint32_t chopconf = driver.CHOPCONF();

  Serial.print("GSTAT=0x");
  Serial.print(driver.GSTAT(), HEX);
  Serial.print(" CHOPCONF=0x");
  Serial.print(chopconf, HEX);
  Serial.print(" TOFF=");
  Serial.print(chopconf & 0x0F);
  Serial.print(" GCONF=0x");
  Serial.print(driver.GCONF(), HEX);
  Serial.print(" DRV_STATUS=0x");
  Serial.print(driver.DRV_STATUS(), HEX);
  Serial.print(" XACTUAL=");
  Serial.print(driver.XACTUAL());
  Serial.print(" VACTUAL=");
  Serial.println(driver.VACTUAL());

  delay(500);
}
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
  delay(1000);     
}*/     
