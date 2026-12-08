#include "encoder_tasks.hpp"

#include <atomic>
#include <cstdint>

#include "stdio.h"

#include "pico/stdlib.h"

#include "FreeRTOS.h"
#include "task.h"

#include "config.hpp"

void encoderSampleTask(void *p);

// Yes this looks insane, but it does make great sense.
std::atomic<std::int32_t> aziCount(0);
std::atomic<std::int32_t> eleCount(0);

// This is a Look-up-table. Each index corresponds to how the previous and current position state relate. If its +1 it means a travel forwards, if its -1 its travel backwards, if its 0 its no movement or illegal jump. 
static constexpr std::int8_t QDEC[16] = {
     0, +1, -1,  0,
    -1,  0,  0, +1,
    +1,  0,  0, -1,
     0, -1, +1,  0
};

static std::uint8_t aziPrev = 0;   
static std::uint8_t elePrev = 0;

static inline void updateAxis(std::atomic<std::int32_t>& count, std::uint8_t& prev,
                              std::uint32_t all, uint pinA, uint pinB)
{
    const std::uint8_t cur = (((all >> pinA) & 1u) << 1) | ((all >> pinB) & 1u);
    const std::int8_t step = QDEC[(prev << 2) | cur];
    prev = cur;
    if (step != 0) count.fetch_add(step, std::memory_order_relaxed);
}

// from https://forums.raspberrypi.com/viewtopic.php?t=314186#p1881898 (some of it)!
void gpioCallback(uint gpio, std::uint32_t eventMask)
{
    const std::uint32_t all = gpio_get_all();   // one snapshot of all pins
    if (gpio == config::encoder::AZI_A || gpio == config::encoder::AZI_B)
        updateAxis(aziCount, aziPrev, all, config::encoder::AZI_A, config::encoder::AZI_B);
    else if (gpio == config::encoder::ELE_A || gpio == config::encoder::ELE_B)
        updateAxis(eleCount, elePrev, all, config::encoder::ELE_A, config::encoder::ELE_B);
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
    constexpr std::uint32_t BOTH = GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL;

    const std::uint32_t all = gpio_get_all();   // real starting state
    aziPrev = (((all >> config::encoder::AZI_A) & 1u) << 1) | ((all >> config::encoder::AZI_B) & 1u);
    elePrev = (((all >> config::encoder::ELE_A) & 1u) << 1) | ((all >> config::encoder::ELE_B) & 1u);

    gpio_set_irq_enabled_with_callback(config::encoder::AZI_A, BOTH, true, &gpioCallback);
    gpio_set_irq_enabled(config::encoder::AZI_B, BOTH, true);
    gpio_set_irq_enabled(config::encoder::ELE_A, BOTH, true);
    gpio_set_irq_enabled(config::encoder::ELE_B, BOTH, true);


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
        // Acquire current encoder positions
        EncoderPosition pos = getEncoderPosition();

        // Timestamp corresponding to the encoder measurement
        std::uint64_t timestamp = time_us_64();

        // Convert encoder counts to physical angles in degrees
        double azi = static_cast<double>(pos.azi) /
                     config::encoder::AZI_PULSE_PER_DEG;

        double ele = static_cast<double>(pos.ele) /
                     config::encoder::ELE_PULSE_PER_DEG;

        // Transmit measured antenna position to Raspberry Pi
        printf("POS,%llu,%.3f,%.3f\n",
               static_cast<unsigned long long>(timestamp),
               azi,
               ele);

        // Maintain periodic encoder sampling
        xTaskDelayUntil(
            &lastWake,
            pdMS_TO_TICKS(config::encoder::sampleTimeMs)
        );
    }
}