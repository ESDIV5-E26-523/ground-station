#include "motor_tasks.hpp"

#include "stdio.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

#include "motor/motor.hpp"
#include "motor/encoder_tasks.hpp"
#include "stuPID/stuPID.hpp"
#include "queues/set_point_queue.hpp"
#include "config.hpp"

void motorControlTask(void *p);

void setupMotor(void)
{
    printf("setting up Motor tasks\n");
    TaskHandle_t task;
    xTaskCreate(
        motorControlTask,
        "MotorThread",
        config::task::motor::stack,
        NULL,
        config::task::motor::priority,
        &task
    );
}

void motorControlTask(void *p)
{
    motor azi(
        config::motor::AZI_F_PWM,
        config::motor::AZI_F_EN,
        config::motor::AZI_R_PWM,
        config::motor::AZI_R_EN,
        config::motor::PWM_FREQ
    );
    motor ele(
        config::motor::ELE_F_PWM,
        config::motor::ELE_F_EN,
        config::motor::ELE_R_PWM,
        config::motor::ELE_R_EN,
        config::motor::PWM_FREQ
    );

    // magic values for now
    // todo get these values from motor::_wrap
    stuPID aziPID(-1999, 1999, config::encoder::sampleTimeMs, 0.6, 1, 0.12);
    stuPID elePID(-1999, 1999, config::encoder::sampleTimeMs, 0.6, 1, 0.06);

    azi.init();
    ele.init();

    EncoderPosition setPoint{0,0};

    TickType_t lastWake = xTaskGetTickCount();

    while(1)
    {
        EncoderPosition newSetPoint;
        while (xQueueReceive(setPointQueue, &newSetPoint, 0) == pdTRUE)
        {
            setPoint = newSetPoint;
            aziPID.setPoint(setPoint.azi);
            elePID.setPoint(setPoint.ele);
        }

        EncoderPosition currentPos = getEncoderPosition();

        double aziResult = aziPID.compute(currentPos.azi);
        double eleResult = elePID.compute(currentPos.ele);

        // set the speed equal to "how far" the pid says we are from the correct position
        // todo replace with actual speed calculation
        azi.setSpeed((std::int16_t)aziResult);
        ele.setSpeed((std::int16_t)eleResult);

        xTaskDelayUntil(&lastWake, pdMS_TO_TICKS(config::encoder::sampleTimeMs));
    }
}