#include <TMCStepper.h>
#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include "AS5600.h"
#include <ArduPID.h>

// Serial communication
#define SERIAL_TX_PIN PG14
#define SERIAL_RX_PIN PG9
HardwareSerial MySerial(SERIAL_RX_PIN, SERIAL_TX_PIN);

// TMC5160 Configuration
#define R_SENSE 0.075f
#define DRIVER_ADDRESS 0b00
#define EN_PIN           PF14
#define CS_PIN           PF12
#define SW_MOSI          PA7
#define SW_MISO          PA6
#define SW_SCK           PA5
#define STEP_PIN         PF13
#define DEADBAND       5  // Deadband for PID input in degrees
// Create TMC5160 driver instance
TMC5160Stepper driver(CS_PIN, R_SENSE, SW_MOSI, SW_MISO, SW_SCK);

// AS5600 sensor
AS5600 as5600;
ArduPID myPID;

// PID Controller variables - POSITION CONTROL
double Setpoint, Input, Output;
double Kp = 2.0, Ki = 0.1, Kd = 0.1;  // Much smaller PID gains for stable control

// Control variables
long targetSteps = 0;            // Target position in steps
float currentAngle = 0.0;        // Current position in degrees (from AS5600)
float totalAngle = 0.0;          // Total accumulated angle for multi-turn tracking
float lastAngle = 0.0;           // Last angle reading for multi-turn detection
long stepperPosition = 0;        // Current stepper position in steps
long targetStepperPosition = 0;  // Target stepper position in steps
bool systemEnabled = false;
bool pidDebugEnabled = false;    // Flag for PID debug output
bool stepLossDetection = true;   // Enable step loss detection
float stepLossThreshold = 5.0;   // Degrees difference to detect step loss
unsigned long lastStepLossCheck = 0;  // Last time we checked for step loss
const float DEGREES_PER_STEP = 360.0 / (64* 200.0); // Degrees per step (360 / microsteps * steps_per_rev)
const long POSITION_TOLERANCE = 20; // Acceptable position error in steps
long expectedSteps = (long)(totalAngle / DEGREES_PER_STEP);
long actualSteps = driver.XACTUAL();
long stepDifference = abs(expectedSteps - actualSteps);
long correctedTarget; 
long as5600Position ;
float angleDifference;
// Function declarations
void handleSerialCommands();
void runClosedLoopControl();
void printStatus();
void SystemClock_Config(void);

void setup() {
  // Initialize serial communication
  SystemClock_Config();

  MySerial.begin(115200);
  delay(2000);
  myPID.begin(&Input, &Output, &Setpoint, Kp, Ki, Kd);
  MySerial.println("=== Closed Loop Stepper Control System ===");
  MySerial.println("TMC5160 + AS5600 + PID Controller");
  MySerial.println("Commands: s<angle> = set target, e = enable/disable, r = reset");
  
  // Initialize I2C for AS5600
  Wire.begin((uint32_t)PB9, (uint32_t)PB8);
  
  // Initialize AS5600
  if (as5600.isConnected()) {
    MySerial.println("✓ AS5600 sensor connected");
    MySerial.print("AS5600 Address: 0x");
    MySerial.println(as5600.getAddress(), HEX);
  } else {
    MySerial.println("❌ AS5600 sensor not found!");
  }
  
  // Initialize TMC5160
  SPI.begin();
  driver.begin();
  driver.toff(3);                 // Chopper off time
  driver.microsteps(64);         // 256 microsteps for precision
  driver.rms_current(50);        // RMS current in mA
  //driver.ihold(5);
  driver.en_pwm_mode(true);       // Enable stealthChop
  //driver.pwm_autoscale(true);     // Enable automatic current scaling
  driver.shaft(true);
  // Motion parameters - CONSTANT VELOCITY POSITION CONTROL
  driver.VMAX(20000);             // Constant velocity for all moves
  driver.AMAX(1000);             // Fast acceleration to reach VMAX
  driver.DMAX(1000);             // Fast deceleration from VMAX
  driver.VSTOP(10);               // Stop velocity
  driver.a1(1000);
  driver.v1(20000);
  driver.d1(1400);
  driver.RAMPMODE(0);             // Position mode (not velocity mode)
  
  pinMode(EN_PIN, OUTPUT);
  digitalWrite(EN_PIN, LOW);      // Enable driver
  
  MySerial.println("✓ TMC5160 initialized for position control");
  MySerial.print("Constant velocity: ");
  MySerial.println(driver.VMAX());
  
  // Initialize PID controller for POSITION control
  Setpoint = 0.0;                 // Start at 0 steps
  myPID.setOutputLimits(-50, 50);  // Much smaller PID correction limits (±50 steps)
  myPID.setSampleTime(20);        // 20ms sample time for position control
  myPID.start();
  
  MySerial.println("✓ PID Controller initialized for AS5600 feedback control");
  MySerial.println("   • PID input: AS5600 angle reading");
  MySerial.println("   • PID output limits: ±50 steps");
  MySerial.println("   • Sample time: 20ms");
  MySerial.println("   • Reduced gains for angle-based control");
  MySerial.println("   • Multi-turn tracking enabled");
  
  // Get initial position and sync stepper
  currentAngle = as5600.rawAngle() * 0.087890625;  // Convert to degrees
  totalAngle = currentAngle;      // Initialize total angle
  lastAngle = currentAngle;       // Initialize last angle for tracking
  targetSteps = 0;  // Start at step 0
  Setpoint = 0;     // PID setpoint in degrees
  stepperPosition = 0;
  targetStepperPosition = 0;
  driver.XACTUAL(0);  // Reset stepper position to 0
  
  MySerial.print("Initial AS5600 position: ");
  MySerial.print(currentAngle);
  MySerial.println("° (Step 0)");
  MySerial.println("System ready! AS5600-based PID position control");
  MySerial.println("Type 'h' for help");
}

void loop() {
  static unsigned long lastUpdate = 0;
  static unsigned long lastPrint = 0;
  
  // Handle serial commands
  handleSerialCommands();
  // Update control loop every 10ms
  if (millis() - lastUpdate >= 10) {
    lastUpdate = millis();
    
    if (systemEnabled) {
      runClosedLoopControl();
    }
  }
  
  // Print status every 500ms
  if (millis() - lastPrint >= 500) {
    lastPrint = millis();
    if (systemEnabled) {
      printStatus();
    }
  }
}

void handleSerialCommands() {
  if (MySerial.available()) {
    String command = MySerial.readStringUntil('\n');
    command.trim();
    
    if (command.startsWith("s")) {
      // Set target steps: s12800
      long steps = command.substring(1).toInt();
      if (steps >= -1000000 && steps <= 1000000) {  // Increased range: ~7000 degrees
        
        targetSteps = steps;
        Setpoint = targetSteps * DEGREES_PER_STEP;  // PID setpoint in degrees
        
        MySerial.print("🎯 NEW TARGET: Move to ");
        MySerial.print(targetSteps);
        MySerial.print(" steps (");
        MySerial.print(targetSteps * DEGREES_PER_STEP, 1);
        MySerial.println("°)");
        
        if (!systemEnabled) {
          MySerial.println("ℹ Use 'e' to enable system");
        } else {
          MySerial.println("🚀 Motor moving to new target position...");
        }
      } else {
        MySerial.println("❌ Steps must be between -1,000,000 and 1,000,000");
      }
    }
    else if (command.equals("e")) {
      // Enable/disable system
      systemEnabled = !systemEnabled;
      if (systemEnabled) {
        MySerial.println("✓ System ENABLED - Closed loop active");
        // Reset PID
        
        // Get current position for smooth start
        currentAngle = as5600.rawAngle() * 0.087890625;
        Input = currentAngle;
      } else {
        MySerial.println("⏸ System DISABLED - Motor stopped");
        driver.VMAX(0);  // Stop motor
        Output = 0;
      }
    }
    else if (command.equals("r")) {
      // Reset position
      currentAngle = as5600.rawAngle() * 0.087890625;
      totalAngle = currentAngle;    // Reset total angle tracking
      lastAngle = currentAngle;     // Reset last angle
      targetSteps = 0;      // Reset target to step 0
      Setpoint = 0;         // Reset PID setpoint to 0 degrees
      stepperPosition = 0;
      targetStepperPosition = 0;
      driver.XACTUAL(0);
      MySerial.print("🔄 Position reset to step 0 (AS5600: ");
      MySerial.print(currentAngle);
      MySerial.println("°)");
    }
    else if (command.startsWith("p")) {
      // Tune PID parameters: p2.0,0.5,0.1
      String params = command.substring(1);
      int comma1 = params.indexOf(',');
      int comma2 = params.indexOf(',', comma1 + 1);
      
      if (comma1 > 0 && comma2 > comma1) {
        Kp = params.substring(0, comma1).toFloat();
        Ki = params.substring(comma1 + 1, comma2).toFloat();
        Kd = params.substring(comma2 + 1).toFloat();
        
        //myPID.setTunings(Kp, Ki, Kd);
        MySerial.print("⚙ PID updated - Kp:");
        MySerial.print(Kp);
        MySerial.print(", Ki:");
        MySerial.print(Ki);
        MySerial.print(", Kd:");
        MySerial.println(Kd);
      } else {
        MySerial.println("❌ Format: p<Kp>,<Ki>,<Kd> (e.g., p2.0,0.5,0.1)");
      }
    }
    else if (command.equals("d")) {
      // Toggle PID debug output
      pidDebugEnabled = !pidDebugEnabled;
      MySerial.print("🔍 PID Debug output: ");
      MySerial.println(pidDebugEnabled ? "ENABLED" : "DISABLED");
      if (pidDebugEnabled) {
        MySerial.println("   • Shows Input, Setpoint, Output, Target values");
        MySerial.println("   • Updated every PID calculation cycle");
      }
    }
    else if (command.startsWith("l")) {
      // Set PID output limits: l1000 (sets ±1000 steps)
      long limit = command.substring(1).toInt();
      if (limit > 0 && limit <= 10000) {
        myPID.setOutputLimits(-limit, limit);
        MySerial.print("⚙ PID output limits set to ±");
        MySerial.print(limit);
        MySerial.print(" steps (±");
        MySerial.print(limit * DEGREES_PER_STEP, 1);
        MySerial.println("°)");
      } else {
        MySerial.println("❌ Limit must be between 1 and 10000 steps");
      }
    }
    else if (command.equals("sync")) {
      // Synchronize AS5600 total angle with stepper position
      stepperPosition = driver.XACTUAL();
      float expectedAngle = stepperPosition * DEGREES_PER_STEP;
      totalAngle = expectedAngle;
      currentAngle = as5600.rawAngle() * 0.087890625;
      lastAngle = currentAngle;
      
      MySerial.print("🔄 Synchronized AS5600 tracking: ");
      MySerial.print("Stepper=");
      MySerial.print(stepperPosition);
      MySerial.print(" steps → Expected=");
      MySerial.print(expectedAngle, 1);
      MySerial.print("° | AS5600=");
      MySerial.print(currentAngle, 1);
      MySerial.println("°");
    }
    else if (command.equals("sl")) {
      // Toggle step loss detection
      stepLossDetection = !stepLossDetection;
      MySerial.print("🔧 Step loss detection: ");
      MySerial.println(stepLossDetection ? "ENABLED" : "DISABLED");
    }
    else if (command.startsWith("slt")) {
      // Set step loss threshold
      float newThreshold = command.substring(3).toFloat();
      if (newThreshold > 0) {
        stepLossThreshold = newThreshold;
        MySerial.print("🔧 Step loss threshold set to: ");
        MySerial.print(stepLossThreshold);
        MySerial.println("°");
      } else {
        MySerial.println("❌ Invalid threshold. Use 'slt5.0' for 5 degrees");
      }
    }
    else if (command.equals("i")) {
      // Show system info
      //printSystemInfo();
    }
    else if (command.equals("h")) {
      // Help
     // printHelp();
    }
    else {
      MySerial.println("❓ Unknown command. Type 'h' for help");
    }
  }
}

void runClosedLoopControl() {
  // Check for step loss and correct if needed
 // checkStepLoss();
  
  // Read current positions
  uint16_t rawAngle = as5600.rawAngle();
  currentAngle = rawAngle * 0.087890625;  // Convert to degrees (360/4096)

  
  // Handle multi-turn tracking
  float angleDiff = currentAngle - lastAngle;
  
  // Detect crossing 0°/360° boundary
  if (angleDiff > 180.0) {
    // Crossed from 359° to 0° (reverse direction)
    angleDiff -= 360.0;
  } else if (angleDiff < -180.0) {
    // Crossed from 0° to 359° (forward direction)
    angleDiff += 360.0;
  }
  
  // Update total accumulated angle
  totalAngle += angleDiff;
  lastAngle = currentAngle;
  
  // Calculate target angle in degrees
  float targetAngle = targetSteps * DEGREES_PER_STEP;
  
  // Update PID controller inputs
  Input = totalAngle;        // Current total angle from AS5600
  Setpoint = targetAngle;    // Target angle in degrees



  // Run PID controller
  myPID.compute();
   if (angleDifference > DEADBAND|| abs(targetSteps - driver.XACTUAL()) > 50) {//if (abs(Input - Setpoint) > 2.0) {
    // PID has computed a new output - only apply if error > ±1 degree
    // Output is the correction needed in steps
    correctedTarget = targetSteps + (long)Output;
    MySerial.println("PID active");
    // Apply PID correction to target position
    driver.XTARGET(correctedTarget);
    targetStepperPosition = correctedTarget;
    
    // Optional PID debug output
    if (pidDebugEnabled) {
      float angleError = targetAngle - totalAngle;
      MySerial.print("🔍 PID: AS5600=");
      MySerial.print(totalAngle, 2);
      MySerial.print("° Set=");
      MySerial.print(targetAngle, 2);
      MySerial.print("° Err=");
      MySerial.print(angleError, 3);
      MySerial.print("° Out=");
      MySerial.print((long)Output);
      MySerial.print(" Tgt=");
      MySerial.print(correctedTarget);
      
      // Check if PID is saturated
      if (abs(Output) >= 195) {  // Near the ±200 limit
        MySerial.print(" [SATURATED!]");
      }
      MySerial.println();
    }
  
   } else {
    // PID hasn't updated yet, just maintain current target
   // driver.XTARGET(targetSteps);
    targetStepperPosition = targetSteps;
  }
  long as5600Position = as5600.getCumulativePosition()/0.32;
  long sDifference = abs(as5600Position - driver.XACTUAL());
  angleDifference = sDifference * DEGREES_PER_STEP;
  if (angleDifference > stepLossThreshold) {
      driver.XACTUAL(as5600Position);
  }

}

// Step loss detection and correction function

void printStatus() {
  stepperPosition = driver.XACTUAL();  // Get current stepper position
  long stepError = targetSteps - stepperPosition;
  
  // Calculate AS5600 position error
  float targetAngle = targetSteps * DEGREES_PER_STEP;
  float angleError = targetAngle - totalAngle;
  
  // Calculate how many full rotations we're at
  long fullRotations = (long)(totalAngle / 360.0);
  
  // Determine move status
  String status;
  if (abs(angleError) <= (POSITION_TOLERANCE * DEGREES_PER_STEP)) {
    status = "✅ AT TARGET";
  } else {
    status = "🔄 MOVING";
  }
  
  // Add PID indicator if active
  // if (abs(Output) > 10) { // Show if PID is applying significant correction
     //status += " [PID:" + String((long)Output) + "]";
   //}
  
  MySerial.print("📍 ");
  MySerial.print(status);
  MySerial.print(" | Steps:");
  MySerial.print(stepperPosition);
  MySerial.print("/");
  MySerial.print(targetSteps);
  MySerial.print(" | StepErr:");
  MySerial.print(stepError);
  MySerial.print(" | TotalAngle:");
  MySerial.print(totalAngle, 1);
  MySerial.print(" | TargetAngle:");
  MySerial.print(targetAngle, 1);
  MySerial.print("° | AngleErr:");
  MySerial.print(angleError, 1);
  MySerial.print("° | Turns:");
  MySerial.print(fullRotations);
  MySerial.print("° | as5600Position:");
  MySerial.print(as5600Position);
  MySerial.print("° | AngleDiff:");
  MySerial.println(angleDifference);
  // MySerial.print("° | output:");
  // MySerial.println(Output);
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
