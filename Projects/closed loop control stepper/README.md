# Closed Loop Stepper Motor Control System

A comprehensive closed loop control system for TMC stepper motors using AS5600 magnetic encoder feedback and PID control, specifically designed for STM32F446ZE microcontrollers.

## Features

- 🎯 **Step-based positioning**: Direct step input for precise control
- 🔄 **Closed loop feedback**: AS5600 magnetic encoder + TMC5160 position feedback
- ⚙️ **PID control**: Tunable position control with real-time adjustment
- 🚀 **Multi-turn capability**: Support for unlimited rotations with step tracking
- 📡 **Real-time monitoring**: Live position feedback and error correction
- 🛠️ **Easy configuration**: Serial command interface for all settings
- 🔧 **Position maintenance**: Active position holding with drift correction

## Hardware Requirements

### Microcontroller
- STM32F446ZE (Nucleo-F446ZE or compatible)

### Motor Driver
- TMC5160 stepper driver with SPI interface
- Sense resistor: 0.075Ω (configurable)

### Position Sensor
- AS5600 magnetic encoder with I2C interface
- Diametrically magnetized magnet

### Stepper Motor
- NEMA 17 or compatible
- 200 steps per revolution (1.8° step angle)

## Pin Configuration

### TMC5160 Connections
```
Pin     | STM32F446ZE | Description
--------|-------------|-------------
EN      | PF14        | Enable (active low)
CS      | PF12        | SPI Chip Select
MOSI    | PA7         | SPI Master Out
MISO    | PA6         | SPI Master In
SCK     | PA5         | SPI Clock
```

### AS5600 Connections
```
Pin     | STM32F446ZE | Description
--------|-------------|-------------
SDA     | PB9         | I2C Data
SCL     | PB8         | I2C Clock
VCC     | 3.3V        | Power
GND     | GND         | Ground
```

### Serial Communication
```
Pin     | STM32F446ZE | Description
--------|-------------|-------------
TX      | PG14        | Serial Transmit
RX      | PG9         | Serial Receive
```

## Project Structure

```
src/
├── stepper_closed_loop.cpp    # Main control system implementation
├── stepper_demo.cpp           # Demo/example usage
└── closed_loop_control.cpp    # Original implementation (backup)

include/
└── stepper_closed_loop.h      # Header with definitions and interfaces

lib/
├── AS5600-master/             # AS5600 encoder library
└── TMCStepper/                # TMC stepper driver library
```

## Configuration

### Motor Settings
```cpp
#define MOTOR_CURRENT    100    // RMS current in mA
#define MICROSTEPS       64     // Microsteps (1, 2, 4, 8, 16, 32, 64, 128, 256)
#define STEPS_PER_REV    200    // Full steps per revolution
```

### Control Parameters
```cpp
#define DEFAULT_KP       50.0   // Proportional gain
#define DEFAULT_KI       5.0    // Integral gain
#define DEFAULT_KD       2.0    // Derivative gain
#define POSITION_TOLERANCE 10   // Acceptable error in steps
```

### Motion Profile
```cpp
#define MAX_VELOCITY     20000  // Maximum velocity
#define ACCELERATION     1000   // Acceleration/deceleration
```

## Usage

### Serial Commands

| Command | Description | Example |
|---------|-------------|---------|
| `s<steps>` | Set target position in steps | `s12800` (90° rotation) |
| `e` | Enable/disable system | `e` |
| `r` | Reset position to 0 | `r` |
| `p<Kp>,<Ki>,<Kd>` | Update PID parameters | `p100,10,5` |
| `i` | Show system information | `i` |
| `h` | Show help menu | `h` |

### Step Reference

With 64 microsteps and 200 steps/revolution:
- **Steps per revolution**: 12,800
- **Steps per degree**: ~35.6
- **90° rotation**: 3,200 steps
- **180° rotation**: 6,400 steps
- **360° rotation**: 12,800 steps

### Example Usage

1. **Enable the system**:
   ```
   e
   ```

2. **Move to 90 degrees**:
   ```
   s3200
   ```

3. **Complete one full rotation**:
   ```
   s12800
   ```

4. **Return to home**:
   ```
   s0
   ```

5. **Tune PID for better performance**:
   ```
   p75,8,3
   ```

## Building and Uploading

### PlatformIO Configuration

Add to your `platformio.ini`:

```ini
[env:closed_loop]
platform = ststm32
board = genericSTM32F446ZE
framework = arduino

; Use the new closed loop control file
build_src_filter = +<*> -<main.cpp> +<stepper_closed_loop.cpp>

; Or use the demo version
; build_src_filter = +<*> -<main.cpp> +<stepper_demo.cpp>

lib_deps = 
    br3ttb/PID@^1.2.1
    waspinator/TMC5160@^1.0.0

monitor_speed = 115200
upload_protocol = dfu
```

### Build Commands

```bash
# Build the project
pio run

# Upload to board
pio run --target upload

# Open serial monitor
pio device monitor
```

## Control System Details

### Position Control Loop

1. **Position Reading**: Read current position from TMC5160 and AS5600
2. **Error Calculation**: Calculate position error in steps
3. **PID Control**: Apply PID correction
4. **Move Execution**: Send target position to TMC5160
5. **Position Maintenance**: Monitor and correct position drift

### Dual Feedback System

- **TMC5160 Internal Position**: Step counting for immediate feedback
- **AS5600 Encoder**: Absolute position for error correction
- **Error Detection**: Both step-based and angle-based thresholds
- **Automatic Correction**: Real-time position adjustment

### Multi-Turn Capability

- Track unlimited rotations using step counting
- Maintain absolute position across power cycles (if desired)
- Handle step overflow with proper integer management

## Troubleshooting

### Common Issues

1. **AS5600 not detected**:
   - Check I2C connections (SDA: PB9, SCL: PB8)
   - Verify 3.3V power supply
   - Ensure magnet is properly aligned

2. **TMC5160 not responding**:
   - Check SPI connections
   - Verify CS pin (PF12) is properly connected
   - Check enable pin (PF14) is low

3. **Position drift**:
   - Adjust PID parameters
   - Check mechanical coupling
   - Verify magnet alignment with AS5600

4. **Jerky movement**:
   - Reduce PID gains (especially Kp)
   - Increase position tolerance
   - Check motor current settings

### Performance Tuning

1. **For faster response**:
   - Increase Kp gain
   - Reduce position tolerance
   - Increase max velocity

2. **For smoother movement**:
   - Reduce Kp gain
   - Increase Kd gain
   - Increase acceleration values

3. **For better accuracy**:
   - Increase microsteps
   - Reduce position tolerance
   - Fine-tune PID parameters

## License

This project is open source. Please refer to individual library licenses for TMCStepper, AS5600, and PID libraries.

## Contributing

Feel free to submit issues, feature requests, or pull requests to improve this closed loop control system.