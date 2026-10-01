#include <stdio.h>
#include "pico/stdlib.h"
#include "FreeRTOS.h"
#include "task.h"


void mainTask(void *params)
{
    bool on = true;
    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, 1);

    while(1)
    {
        on = !on;
        gpio_put(PICO_DEFAULT_LED_PIN, on);
        printf("switching\n");
        vTaskDelay(500);
    }
}





int main()
{
    stdio_init_all();

    TaskHandle_t task;
    xTaskCreate(mainTask, "MainThread", 1024, NULL, (tskIDLE_PRIORITY + 1UL), &task);

    vTaskStartScheduler();

    while (true) {
        printf("Hello, world!\n");
        sleep_ms(1000);
    }
}
