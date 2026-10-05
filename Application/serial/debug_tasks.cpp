#include "debug_tasks.hpp"

#include "stdlib.h"
#include "stdio.h"

#include "pico/stdio.h"

#include "FreeRTOS.h"
#include "task.h"

#include "encoder/encoder_tasks.hpp"
#include "motor/motor_tasks.hpp"

#include "config.hpp"


void serialDebugTask(void *p);

namespace
{
    TaskHandle_t debugTask = nullptr;
}

bool setupDebug()
{
    if (debugTask != nullptr)
    {
        return false;
    }
    BaseType_t result = xTaskCreate(
        serialDebugTask,
        "DebugThread",
        config::task::debug::stack,
        NULL,
        config::task::debug::priority,
        &debugTask
    );

    return result == pdPASS;
}

bool deleteDebug()
{
    if (debugTask == nullptr)
    {
        return false;
    }
    TaskHandle_t task = debugTask;
    debugTask = nullptr;

    vTaskDelete(task);
    return true;
}

void serialDebugTask(void *p)
{
    TickType_t lastWake = xTaskGetTickCount();
    MotorDebugStatus motorStatus{};

    while(1)
    {
        getMotorDebugStatus(motorStatus);

        double ele = motorStatus.elePosition / (double)config::encoder::ELE_PULSE_PER_DEG;
        double azi = motorStatus.aziPosition / (double)config::encoder::AZI_PULSE_PER_DEG;

        printf("\033[s\033[1;1H"); // save cursor and move to top left corner
        printf(
            "\033[2K"
            "Encoder pos: EL: %.1f, AZ: %.1f\n",
            motorStatus.elePosition,
            motorStatus.aziPosition
        );
        printf(
            "\033[2K"
            "Real Angles: EL: %.1f, AZ: %.1f\n",
            ele,
            azi
        );
        printf(
            "\033[2K"
            "Motor speeds: EL: %.1f, AZ: %.1f\n",
            motorStatus.eleSpeed,
            motorStatus.aziSpeed
        );
        printf(
            "\033[2K"
            "PID outputs: EL: %.1f, AZ: %.1f\n",
            motorStatus.eleOutput,
            motorStatus.aziOutput
        );
        printf(
            "\033[2K"
            "PID setpoints: EL: %.1f, AZ: %.1f\n",
            motorStatus.eleSetpoint,
            motorStatus.aziSetpoint
        );
        printf("\033[u"); // restore cursor
        
        xTaskDelayUntil(&lastWake, pdMS_TO_TICKS(500));
    }
}