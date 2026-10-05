#pragma once

#include <cstdint>

class motor
{
private:
    std::uint32_t _pwmForwardPin;
    std::uint32_t _enForwardPin;
    std::uint32_t _pwmReversePin;
    std::uint32_t _enReversePin;
    std::uint32_t _frequency;
    std::uint16_t _wrap = 1999; // 2000 individual pwm levels - gives a max freq = 70000 Hz

    unsigned int _forwardChannel;
    unsigned int _forwardSlice;
    unsigned int _reverseChannel;
    unsigned int _reverseSlice;

public:
    motor(
        std::uint32_t pwmForwardPin,
        std::uint32_t enForwardPin,
        std::uint32_t pwmReversePin,
        std::uint32_t enReversePin,
        std::uint32_t frequency
    );
    void init();
    void setSpeed(std::int16_t speed);
};

