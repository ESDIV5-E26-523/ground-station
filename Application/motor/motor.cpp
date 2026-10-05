#include "motor.hpp"

#include <cmath>

#include "pico/stdlib.h"
#include "hardware/pwm.h"

motor::motor(
    std::uint32_t pwmForwardPin,
    std::uint32_t enForwardPin,
    std::uint32_t pwmReversePin,
    std::uint32_t enReversePin,
    std::uint32_t frequency
) : _pwmForwardPin(pwmForwardPin),
    _enForwardPin(enForwardPin),
    _pwmReversePin(pwmReversePin),
    _enReversePin(enReversePin),
    _frequency(frequency)
{
    if (_frequency > 70000)
    {
        _frequency = 70000;
    }
}

void motor::init()
{
    // Init PWM outputs
    gpio_set_function(_pwmForwardPin, GPIO_FUNC_PWM);
    gpio_set_function(_pwmReversePin, GPIO_FUNC_PWM);

    // Convert pin numbers to the values we actually use
    _forwardChannel = pwm_gpio_to_channel(_pwmForwardPin);
    _forwardSlice = pwm_gpio_to_slice_num(_pwmForwardPin);
    _reverseChannel = pwm_gpio_to_channel(_pwmReversePin);
    _reverseSlice = pwm_gpio_to_slice_num(_pwmReversePin);

    // create config that gives the target pwm frequency
    pwm_config config = pwm_get_default_config();
    float clk_div = SYS_CLK_HZ / ((float)_frequency * (float)(_wrap + 1));

    pwm_config_set_clkdiv(&config, clk_div);
    pwm_config_set_wrap(&config, _wrap);

    // start PWM with the given config
    pwm_init(_forwardSlice, &config, true);
    pwm_init(_reverseSlice, &config, true);

    // Set level to 0, thus stopping the motors
    pwm_set_chan_level(_forwardSlice, _forwardChannel, 0);
    pwm_set_chan_level(_reverseSlice, _reverseChannel, 0);

    // Init Motor Enable outputs
    gpio_init(_enForwardPin);
    gpio_init(_enReversePin);

    gpio_set_dir(_enForwardPin, GPIO_OUT);
    gpio_set_dir(_enReversePin, GPIO_OUT);

    // Enable the motors
    gpio_put(_enForwardPin, 1);
    gpio_put(_enReversePin, 1);
}

void motor::setSpeed(std::int16_t speed)
{
    std::uint16_t absSpeed = std::abs(speed);
    std::uint16_t level = std::min(absSpeed, _wrap);
    level = std::max((std::uint16_t)500, level);

    pwm_set_chan_level(_forwardSlice, _forwardChannel, 0);
    pwm_set_chan_level(_reverseSlice, _reverseChannel, 0);

    //todo: make sure these are the right way around 
    if (speed > 30)
    {
        pwm_set_chan_level(_forwardSlice, _forwardChannel, level);
    }
    else if (speed < 30)
    {
        pwm_set_chan_level(_reverseSlice, _reverseChannel, level);
    }
}