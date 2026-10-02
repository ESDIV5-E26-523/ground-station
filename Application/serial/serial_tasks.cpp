#include "serial_tasks.hpp"

#include "stdlib.h"
#include "stdio.h"

#include "pico/stdio.h"

#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"

#include "queues/led_queue.hpp"
#include "serial/easycom.hpp"
#include "config.hpp"

void serialRecieveTask(void *p);

void setupSerial(void)
{
    printf("setting up serial tasks\n");
    TaskHandle_t task;
    xTaskCreate(
        serialRecieveTask,
        "SerialThread",
        config::task::serial::stack,
        NULL,
        config::task::serial::priority,
        &task
    );
}

void serialRecieveTask(void *p)
{
    constexpr size_t BUFSIZE = 64;
    char buffer[BUFSIZE];
    size_t idx = 0;

    while(true)
    {
        vTaskDelay(pdMS_TO_TICKS(5));
        int c = getchar_timeout_us(0);

        if (c == PICO_ERROR_TIMEOUT)
        {
            continue;
        }

        if (c == '\n' || c == '\r')
        {
            buffer[idx] = '\0';

            int duty = atoi(buffer);

            if (duty < 0)
            {
                duty = 0;
            }
            if (duty > 100)
            {
                duty = 100;
            }

            uint8_t dutyValue = static_cast<uint8_t>(duty);

            xQueueSend(ledDutyQueue, &dutyValue, 0);

            //printf("PWM duty: %d%%\n", duty);
            handleInput(buffer, idx);

            idx = 0;
        }
        else if (idx < BUFSIZE -1)
        {
            buffer[idx] = (char)c;
            idx++;
        }
    }
}