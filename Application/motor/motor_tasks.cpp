#include "motor_tasks.hpp"

#include "stdio.h"

#include "FreeRTOS.h"
#include "task.h"

#include "motor/motor.hpp"
#include "encoder/encoder_tasks.hpp"
#include "stuPID/stuPID.hpp"
#include "queues/motor_cmd_queue.hpp"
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

    aziPID.setPoint(0);
    elePID.setPoint(0);

    TickType_t lastWake = xTaskGetTickCount();

    while(1)
    {
        MotorCommand command;
        while (motorCommandQueueRecieve(command))
        {
            switch (command.type)
            {
            case MotorCommand::Type::SetPoint:
                aziPID.setPoint(command.position.azi);
                elePID.setPoint(command.position.ele);
                break;

            case MotorCommand::Type::SetAziPID:
                aziPID.setParam(
                    command.pid.Kp,
                    command.pid.Ki,
                    command.pid.Kd
                );
                break;

            case MotorCommand::Type::SetElePID:
                elePID.setParam(
                    command.pid.Kp,
                    command.pid.Ki,
                    command.pid.Kd
                );
                break;
            }
        }

        EncoderPosition currentPos = getEncoderPosition();

        double aziResult = aziPID.compute(currentPos.azi);
        double eleResult = elePID.compute(currentPos.ele);

        // set the speed equal to "how far" the pid says we are from the correct position
        // todo replace with actual speed calculation
        taskENTER_CRITICAL();
        azi.setSpeed((std::int16_t)aziResult);
        ele.setSpeed((std::int16_t)eleResult);
        taskEXIT_CRITICAL();

        xTaskDelayUntil(&lastWake, pdMS_TO_TICKS(config::encoder::sampleTimeMs));
    }
}