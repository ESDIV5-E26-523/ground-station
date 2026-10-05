#include "motor_cmd_queue.hpp"

#include "stdio.h"

#include "FreeRTOS.h"
#include "queue.h"

namespace
{
    QueueHandle_t motorCommandQueue = nullptr;
}


void createMotorCommandQueue(void)
{
    motorCommandQueue = xQueueCreate(
        8,
        sizeof(MotorCommand)
    );

    if (motorCommandQueue == nullptr)
    {
        printf("could not create motorCommandQueue\n");
        while(1)
        {
            tight_loop_contents();
        }
    }
}

bool motorCommandQueueSend(const MotorCommand& command)
{
    return xQueueSend(
        motorCommandQueue,
        &command,
        0
    ) == pdPASS; 
}

bool motorCommandQueueRecieve(MotorCommand& command)
{
    return xQueueReceive(
        motorCommandQueue,
        &command,
        0
    ) == pdPASS;
}