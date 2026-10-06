#pragma once

#include <cstdint>

#include "FreeRTOS.h"
#include "task.h"

namespace config
{
    namespace version
    {
        constexpr std::uint8_t mayor =      0;
        constexpr std::uint8_t minor =      0;
        constexpr std::uint8_t bugfix =     0;
    } // namespace version
    

    namespace motor
    {
        //TODO figure out correct pins
        constexpr std::uint32_t AZI_F_PWM = 2;
        constexpr std::uint32_t AZI_F_EN =  3;
        constexpr std::uint32_t AZI_R_PWM = 1;
        constexpr std::uint32_t AZI_R_EN =  0;

        constexpr std::uint32_t ELE_F_PWM = 6;
        constexpr std::uint32_t ELE_F_EN =  7;
        constexpr std::uint32_t ELE_R_PWM = 5;
        constexpr std::uint32_t ELE_R_EN =  4;

        constexpr double AZI_KP = 0.5;
        constexpr double AZI_KI = 1;
        constexpr double AZI_KD = 0.06;

        constexpr double ELE_KP = 0.5;
        constexpr double ELE_KI = 1;
        constexpr double ELE_KD = 0.06;

        constexpr std::uint32_t PWM_FREQ =  20000;
    } // namespace motor

    namespace encoder
    {
        //TODO figure out correct pins
        constexpr std::uint32_t AZI_A =     11;
        constexpr std::uint32_t AZI_B =     10;
        constexpr std::uint32_t AZI_PULSE_PER_ROT = 1800; // 0.2 degrees per pulse //todo double-check number
        constexpr std::uint32_t AZI_PULSE_PER_DEG = AZI_PULSE_PER_ROT/360;

        constexpr std::uint32_t ELE_A =     9;
        constexpr std::uint32_t ELE_B =     8;
        constexpr std::uint32_t ELE_PULSE_PER_ROT = 1800; // 0.2 degrees per pulse //todo double-check number
        constexpr std::uint32_t ELE_PULSE_PER_DEG = ELE_PULSE_PER_ROT/360;

        constexpr std::uint32_t sampleTimeMs = 20;
    } // namespace encoder

    // all config related to tasks
    namespace task
    {
        namespace motor
        {
            constexpr UBaseType_t priority = tskIDLE_PRIORITY + 3;
            constexpr std::uint32_t stack = 1024;
        } // namespace motor

        namespace encoder
        {
            constexpr UBaseType_t priority = tskIDLE_PRIORITY + 3;
            constexpr std::uint32_t stack = 1024;
        } // namespace encoder
        
        namespace serial
        {
            constexpr UBaseType_t priority = tskIDLE_PRIORITY + 2;
            constexpr std::uint32_t stack = 1024;
        } // namespace serial
                
        namespace debug
        {
            constexpr UBaseType_t priority = tskIDLE_PRIORITY + 1;
            constexpr std::uint32_t stack = 1024;
        } // namespace debug
        
    } // namespace task
    
} // namespace config
