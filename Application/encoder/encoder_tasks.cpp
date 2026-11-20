#include "encoder_tasks.hpp"

#include <atomic>
#include <cstdint>

#include "stdio.h"

#include "pico/stdlib.h"

#include "FreeRTOS.h"
#include "task.h"

#include "config.hpp"

void encoderSampleTask(void *p);

// Atomic so we can read/write in interrupts
std::atomic<std::int32_t> aziCount(0);
std::atomic<std::int32_t> eleCount(0);

// from https://forums.raspberrypi.com/viewtopic.php?t=314186#p1881898
void gpioCallback(uint gpio, std::uint32_t eventMask) //TODO: Make real quadrature encoder... measure rising and falling on both edges.... :D
{
    if (gpio == config::encoder::AZI_A)
    {
        aziCount.fetch_add(
            (gpio_get(config::encoder::AZI_B)<<1)-1, // Only outputs logic 0 or 1, bitshift multiplies with 2, then minus one to get direction 1 or -1
            std::memory_order_relaxed
        );
        return;
    }
    if (gpio == config::encoder::ELE_A)
    {
        eleCount.fetch_add(
            (gpio_get(config::encoder::ELE_B)<<1)-1, // ^ same as upstairs
            std::memory_order_relaxed
        );
        return;
    }
}

EncoderPosition getEncoderPosition()
{
    return {
        aziCount.load(std::memory_order_relaxed),
        eleCount.load(std::memory_order_relaxed)
    };
}

void resetEncoderPosition(void)
{
    aziCount.store(0, std::memory_order_relaxed);
    eleCount.store(0, std::memory_order_relaxed);
}


void setupEncoder(void)
{
    // Initialize (also sets to input)
    gpio_init(config::encoder::AZI_A);
    gpio_init(config::encoder::AZI_B);
    gpio_init(config::encoder::ELE_A);
    gpio_init(config::encoder::ELE_B);

    // not sure if this is needed
    gpio_pull_down(config::encoder::AZI_A);
    gpio_pull_down(config::encoder::AZI_B);
    gpio_pull_down(config::encoder::ELE_A);
    gpio_pull_down(config::encoder::ELE_B);

    // Register callback function for the triggering A pins on the encoder
    gpio_set_irq_enabled_with_callback(config::encoder::AZI_A, GPIO_IRQ_EDGE_RISE, true, &gpioCallback);
    gpio_set_irq_enabled(config::encoder::ELE_A, GPIO_IRQ_EDGE_RISE, true);


    printf("setting up Encoder tasks\n");
    TaskHandle_t task;
    xTaskCreate(
        encoderSampleTask,
        "EncoderThread",
        config::task::encoder::stack,
        NULL,
        config::task::encoder::priority,
        &task
    );

}

void encoderSampleTask(void *p)
{
    TickType_t lastWake = xTaskGetTickCount();

    while(1)
    {
        // get pos at this timestamp
        EncoderPosition pos = getEncoderPosition();

        // todo calculate position or smth idk

        xTaskDelayUntil(&lastWake, pdMS_TO_TICKS(config::encoder::sampleTimeMs));
    }

}