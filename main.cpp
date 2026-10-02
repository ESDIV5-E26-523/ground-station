#include <stdio.h>

#include "pico/stdlib.h"

#include "FreeRTOS.h"
#include "task.h"

#include "serial/serial_tasks.hpp"
#include "led/led_tasks.hpp"
#include "motor/encoder_tasks.hpp"
#include "motor/motor_tasks.hpp"
#include "queues/led_queue.hpp"
#include "queues/set_point_queue.hpp"

int main()
{
    stdio_init_all();

    while (!stdio_usb_connected())
    {
        sleep_ms(10);
    }

    ledDutyQueue = xQueueCreate(
        8,
        sizeof(uint8_t)
    );
    
    if (ledDutyQueue == nullptr)
    {
        printf("oh and no. led q is ded\n");
        while(1)
        {
            tight_loop_contents();
        }
    }

    setPointQueue = xQueueCreate(
        1,
        sizeof(EncoderPosition)
    );

    if (setPointQueue == nullptr)
    {
        printf("oh and no. led q is ded\n");
        while(1)
        {
            tight_loop_contents();
        }
    }

    setupSerial();
    setupLed();
    setupEncoder();
    setupMotor();

    vTaskStartScheduler();

    while (true) {
        tight_loop_contents();
    }
}
