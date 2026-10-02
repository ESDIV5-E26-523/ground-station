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
        constexpr std::uint32_t AZI_F_PWM = 0;
        constexpr std::uint32_t AZI_F_EN =  1;
        constexpr std::uint32_t AZI_R_PWM = 2;
        constexpr std::uint32_t AZI_R_EN =  3;

        constexpr std::uint32_t ELE_F_PWM = 4;
        constexpr std::uint32_t ELE_F_EN =  5;
        constexpr std::uint32_t ELE_R_PWM = 6;
        constexpr std::uint32_t ELE_R_EN =  7;

        constexpr std::uint32_t PWM_FREQ =  20000;
    } // namespace motor

    namespace encoder
    {
        //TODO figure out correct pins
        constexpr std::uint32_t AZI_A =     8;
        constexpr std::uint32_t AZI_B =     9;

        constexpr std::uint32_t ELE_A =     10;
        constexpr std::uint32_t ELE_B =     11;

        constexpr std::uint32_t sampleTimeMs = 500;
    } // namespace encoder

    // all config related to tasks
    namespace task
    {
        namespace motor
        {
            constexpr UBaseType_t priority = tskIDLE_PRIORITY + 2;
            constexpr std::uint32_t stack = 1024;
        } // namespace motor

        namespace encoder
        {
            constexpr UBaseType_t priority = tskIDLE_PRIORITY + 2;
            constexpr std::uint32_t stack = 1024;
        } // namespace encoder
        
        namespace serial
        {
            constexpr UBaseType_t priority = tskIDLE_PRIORITY + 1;
            constexpr std::uint32_t stack = 1024;
        } // namespace serial

        // Prime candidate to be removed in future
        namespace led
        {
            constexpr UBaseType_t priority = tskIDLE_PRIORITY + 0;
            constexpr std::uint32_t stack = 1024;
        } // namespace led
        
    } // namespace task
    
} // namespace config
