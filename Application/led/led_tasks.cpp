#include "led_tasks.hpp"

#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"

#include "pico/stdlib.h"
#include "hardware/pwm.h"

#include "stdio.h"

#include "queues/led_queue.hpp"

constexpr uint LED_PIN = PICO_DEFAULT_LED_PIN;

void ledBlinkTask(void *params);

void setupLed(void)
{
    printf("setting up led tasks\n");
    TaskHandle_t task;
    xTaskCreate(ledBlinkTask, "LedThread", 1024, NULL, (tskIDLE_PRIORITY + 1UL), &task);
}

void ledBlinkTask(void *params)
{
    gpio_set_function(LED_PIN, GPIO_FUNC_PWM);

    uint slice = pwm_gpio_to_slice_num(LED_PIN);
    uint channel = pwm_gpio_to_channel(LED_PIN);
    pwm_config config = pwm_get_default_config();

    pwm_config_set_clkdiv(&config, 125.0f);
    pwm_config_set_wrap(&config, 999);
    pwm_init(slice, &config, true);

    uint8_t duty = 100;

    while(1)
    {
        uint8_t newDuty;

        while (xQueueReceive(ledDutyQueue, &newDuty, 0) == pdTRUE)
        {
            duty = newDuty;
        }

        uint16_t level = (duty * 999) / 100;

        pwm_set_chan_level(slice, channel, level);
        vTaskDelay(pdMS_TO_TICKS(500));

        pwm_set_chan_level(slice, channel, 0);
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}