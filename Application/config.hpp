#pragma once

#include <cstdint>

#include "FreeRTOS.h"
#include "task.h"

namespace config
{
    namespace version
    {
        constexpr std::uint8_t mayor =      0;
        constexpr std::uint8_t minor =      6;
        constexpr std::uint8_t bugfix =     0;
    } // namespace version
    
    namespace encoder
    {
        constexpr std::uint32_t AZI_A =     10;
        constexpr std::uint32_t AZI_B =     11;
        constexpr double AZI_PULSE_PER_DEG = 43.08; // 40
        constexpr double AZI_PULSE_PER_ROT = AZI_PULSE_PER_DEG * 360.0; // 3600 cycles * 4 edges

        constexpr std::uint32_t ELE_A =     8;
        constexpr std::uint32_t ELE_B =     9;
        constexpr double ELE_PULSE_PER_DEG = 42.59;
        constexpr double ELE_PULSE_PER_ROT = ELE_PULSE_PER_DEG * 360.0; // 3600 cycles * 4 edges
        
        constexpr std::uint32_t sampleTimeMs = 5; // Remember to change me, and test stuff!
    } // namespace encoder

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
        constexpr double AZI_KP = 450.0; // Default
        constexpr double AZI_KI = 0.0;
        constexpr double AZI_KD = 0.0;

        constexpr double AZI_VEL_FULL_PWM = 1.55 * encoder::AZI_PULSE_PER_DEG;   // 66ish counts/s
        constexpr double AZI_VEL_MAX = 0.8 * AZI_VEL_FULL_PWM; // Limit speed... Correctly
        constexpr double AZI_ACC_MAX = 2 * encoder::AZI_PULSE_PER_DEG; // Faster ramp

        // todo these parameters are scuffed, but work change them into something real and calculated
        constexpr double ELE_KP = 390.0; // Default 
        constexpr double ELE_KI = 0.0;
        constexpr double ELE_KD = 0.0;

        constexpr double ELE_VEL_FULL_PWM = 1.55 * encoder::ELE_PULSE_PER_DEG;   // 66ish counts/s
        constexpr double ELE_VEL_MAX = 0.8 * ELE_VEL_FULL_PWM; // Limit max speed..
        constexpr double ELE_ACC_MAX = 2 * encoder::ELE_PULSE_PER_DEG; // Faster ramp

        constexpr std::uint32_t PWM_FREQ =  20000;
    } // namespace motor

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
