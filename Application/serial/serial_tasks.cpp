#include "serial_tasks.hpp"

#include <cctype>

#include "stdlib.h"
#include "stdio.h"

#include "pico/stdio.h"

#include "FreeRTOS.h"
#include "task.h"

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

            handleInput(buffer, idx);

            idx = 0;
        }
        else if (idx < BUFSIZE -1)
        {
            buffer[idx] = (char)std::toupper(c); // makes command entering easier for the user
            idx++;
        }
    }
}