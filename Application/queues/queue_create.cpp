#include "queue_create.hpp"

#include "FreeRTOS.h"
#include "queue.h"
#include "stdio.h"

#include "queues/motor_cmd_queue.hpp"

void createAllQueues(void)
{
    createMotorCommandQueue();
}