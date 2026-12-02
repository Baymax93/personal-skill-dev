#pragma once

#include <stdint.h>

#include "stm32f4xx_hal.h"

// OneShot125 PWM driver
// Pulse width: 125 us (stop) to 250 us (full throttle)
// Timer must be configured at 1 us resolution (1 MHz tick)
// Period: 2500 us (400 Hz)
class OneshotPwm {
public:
    // throttle range: 0 (stop) to 1000 (full throttle)
    static constexpr uint16_t kThrottleMin = 0;
    static constexpr uint16_t kThrottleMax = 1000;

    // pulse width in timer ticks (1 tick = 1 us)
    static constexpr uint16_t kPulseMinUs = 125;
    static constexpr uint16_t kPulseMaxUs = 250;

    bool begin(TIM_HandleTypeDef *htim, uint32_t channel);
    void setThrottle(uint16_t throttle);  // 0-1000
    void setMinThrottle();               // force minimum pulse (arming)
    bool arm(uint32_t durationMs);       // hold minimum pulse for durationMs

private:
    uint16_t throttleToPulse(uint16_t throttle) const;

    TIM_HandleTypeDef *htim_ = nullptr;
    uint32_t channel_ = 0;
};
