#include "debug_tasks.hpp"

#include "stdlib.h"
#include "stdio.h"

#include "pico/stdio.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

#include "encoder/encoder_tasks.hpp"
#include "motor/motor_tasks.hpp"

#include "config.hpp"

#include "pico/time.h"


void serialDebugTask(void *p);
void serialLogTask(void *p);

namespace
{
    TaskHandle_t debugTask = nullptr;
    volatile bool stopDebug = false;   // set by deleteDebug(), the task ends itself
}

bool setupDebug()
{
    if (debugTask != nullptr)
    {
        return false;
    }
    stopDebug = false;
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

bool setupLogging()
{
    if (debugTask != nullptr)
    {
        return false;
    }
    stopDebug = false;
    xQueueReset(getMotorLogQueue());   // drop samples from before the log started
    BaseType_t result = xTaskCreate(
        serialLogTask,
        "LogThread",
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
    // Do not vTaskDelete another task: if it holds a mutex, the mutex stays locked forever.
    // The task sees the flag and deletes itself at a safe point.
    stopDebug = true;
    return true;
}

void serialDebugTask(void *p)
{
    TickType_t lastWake = xTaskGetTickCount();
    MotorDebugStatus motorStatus{};

    while (!stopDebug)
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
            "PWM outputs: EL: %.1f, AZ: %.1f\n",
            motorStatus.elePwm,
            motorStatus.aziPwm
        );
        printf(
            "\033[2K"
            "PID setpoints: EL: %.1f, AZ: %.1f\n",
            motorStatus.elePidSetpoint,
            motorStatus.aziPidSetpoint
        );
        printf(
            "\033[2K"
            "Profile setpoints: EL: %.1f, AZ: %.1f\n",
            motorStatus.eleProfileSetpoint,
            motorStatus.aziProfileSetpoint
        );
        printf("\033[u"); // restore cursor
        
        xTaskDelayUntil(&lastWake, pdMS_TO_TICKS(500));
    }

    debugTask = nullptr;
    vTaskDelete(NULL);
}

void serialLogTask(void *p)
{
    MotorDebugStatus status{};

    printf("t_us;"
        "encoderAZI;"
        "encoderELE;"
        "setpointProfileAZI;"
        "setpointProfileELE;"
        "setpointPidAZI;"
        "setpointPidELE;"
        "pwmAZI;"
        "pwmELE\n"
    );

    while (!stopDebug)
    {
        // The motor task puts every sample in the queue, so none are lost if printf is slow
        if (xQueueReceive(getMotorLogQueue(), &status, pdMS_TO_TICKS(100)) == pdTRUE)
        {
            printf("%llu;%.2f;%.2f;%.2f;%.2f;%.2f;%.2f;%.2f;%.2f\n",
                (unsigned long long)status.t_us,
                status.aziPosition,
                status.elePosition,
                status.aziProfileSetpoint,
                status.eleProfileSetpoint,
                status.aziPidSetpoint,
                status.elePidSetpoint,
                status.aziPwm,
                status.elePwm
            );
        }
    }

    debugTask = nullptr;
    vTaskDelete(NULL);
}
