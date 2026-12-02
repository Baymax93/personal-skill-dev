#include "dshot_pwm_dma.hpp"

bool OneshotPwm::begin(TIM_HandleTypeDef *htim, uint32_t channel)
{
    if (htim == nullptr) {
        return false;
    }

    htim_ = htim;
    channel_ = channel;

    // start continuous PWM at minimum pulse
    __HAL_TIM_SET_COMPARE(htim_, channel_, kPulseMinUs);

    if (HAL_TIM_PWM_Start(htim_, channel_) != HAL_OK) {
        return false;
    }

    return true;
}

void OneshotPwm::setThrottle(uint16_t throttle)
{
    if (htim_ == nullptr) {
        return;
    }

    __HAL_TIM_SET_COMPARE(htim_, channel_, throttleToPulse(throttle));
}

void OneshotPwm::setMinThrottle()
{
    if (htim_ == nullptr) {
        return;
    }

    __HAL_TIM_SET_COMPARE(htim_, channel_, kPulseMinUs);
}

bool OneshotPwm::arm(uint32_t durationMs)
{
    if (htim_ == nullptr) {
        return false;
    }

    // hold minimum pulse for the full arming duration
    setMinThrottle();
    HAL_Delay(durationMs);

    return true;
}

uint16_t OneshotPwm::throttleToPulse(uint16_t throttle) const
{
    if (throttle > kThrottleMax) {
        throttle = kThrottleMax;
    }

    // map 0-1000 -> 125-250 us
    return static_cast<uint16_t>(kPulseMinUs + (throttle * (kPulseMaxUs - kPulseMinUs)) / kThrottleMax);
}
