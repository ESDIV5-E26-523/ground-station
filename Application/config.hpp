#pragma once

#include <cstdint>

#include "FreeRTOS.h"
#include "task.h"

namespace config
{
    namespace version
    {
        constexpr std::uint8_t mayor =      0;
        constexpr std::uint8_t minor =      1;
        constexpr std::uint8_t bugfix =     0;
    } // namespace version
    

    namespace motor
    {
        constexpr std::uint32_t AZI_F_PWM = 2;
        constexpr std::uint32_t AZI_F_EN =  3;
        constexpr std::uint32_t AZI_R_PWM = 1;
        constexpr std::uint32_t AZI_R_EN =  0;

        constexpr std::uint32_t ELE_F_PWM = 6;
        constexpr std::uint32_t ELE_F_EN =  7;
        constexpr std::uint32_t ELE_R_PWM = 5;
        constexpr std::uint32_t ELE_R_EN =  4;

        // todo these parameters are scuffed, but work change them into something real and calculated
        constexpr double AZI_KP = 500.0;
        constexpr double AZI_KI = 0.0;
        constexpr double AZI_KD = 0.0;

        // todo these parameters are scuffed, but work change them into something real and calculated
        constexpr double ELE_KP = 500.0;
        constexpr double ELE_KI = 0.0;
        constexpr double ELE_KD = 0.0;

        constexpr std::uint32_t PWM_FREQ =  20000;
    } // namespace motor

    namespace encoder
    {
        constexpr std::uint32_t AZI_A =     10;
        constexpr std::uint32_t AZI_B =     11;
        constexpr std::uint32_t AZI_PULSE_PER_ROT = 3600; // 0.1 degrees per pulse
        constexpr std::uint32_t AZI_PULSE_PER_DEG = AZI_PULSE_PER_ROT/360;

        constexpr std::int32_t AZI_DEG_LIMIT = 200; // degrees, the azimuth can only rotate this far in either direction
        constexpr std::int32_t AZI_MAX = AZI_DEG_LIMIT * AZI_PULSE_PER_DEG;
        constexpr std::int32_t AZI_MIN = -AZI_MAX;

        constexpr std::uint32_t ELE_A =     8;
        constexpr std::uint32_t ELE_B =     9;
        constexpr std::uint32_t ELE_PULSE_PER_ROT = 3600; // 0.1 degrees per pulse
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
