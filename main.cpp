#include <stdio.h>

#include "pico/stdlib.h"

#include "FreeRTOS.h"
#include "task.h"

#include "serial/serial_tasks.hpp"
#include "encoder/encoder_tasks.hpp"
#include "motor/motor_tasks.hpp"
#include "queues/queue_create.hpp"

int main()
{
    stdio_init_all();

    while (!stdio_usb_connected())
    {
        sleep_ms(10);
    }

    createAllQueues();

    setupSerial();
    setupEncoder();
    setupMotor();

    vTaskStartScheduler();

    while (true) {
        tight_loop_contents();
    }
}
