#include "motor_tasks.hpp"

#include <cmath>

#include <stdio.h>

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#include "motor/motor.hpp"
#include "encoder/encoder_tasks.hpp"
#include "stuPID/stuPID.hpp"
#include "queues/motor_cmd_queue.hpp"
#include "config.hpp"

void motorControlTask(void *p);

namespace
{
    SemaphoreHandle_t motorDebugMutex;
    MotorDebugStatus motorDebugStatus;
}

void setupMotor(void)
{
    printf("setting up Motor tasks\n");

    motorDebugMutex = xSemaphoreCreateMutex();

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


bool getMotorDebugStatus(MotorDebugStatus& status)
{
    if (xSemaphoreTake(motorDebugMutex, pdMS_TO_TICKS(1)) != pdTRUE)
    {
        return false;
    }

    status = motorDebugStatus;

    xSemaphoreGive(motorDebugMutex);

    return true;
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

        //todo move to own interpolation / map function

        // convert to value between 0 and 1
        double aziT = std::abs(aziResult/1999.0);
        double eleT = std::abs(eleResult/1999.0);

        double aziSign = aziResult < 0 ? -1 : 1;
        double eleSign = eleResult < 0 ? -1 : 1;

        double aziScaled = aziSign*(config::motor::AZI_MIN_PWM + aziT*(1999 - config::motor::AZI_MIN_PWM));
        double eleScaled = eleSign*(config::motor::ELE_MIN_PWM + eleT*(1999 - config::motor::ELE_MIN_PWM));

        if (xSemaphoreTake(motorDebugMutex, 0) == pdTRUE)
        {
            motorDebugStatus.aziPosition = currentPos.azi;
            motorDebugStatus.elePosition = currentPos.ele;

            motorDebugStatus.aziOutput = aziResult;
            motorDebugStatus.eleOutput = eleResult;

            motorDebugStatus.aziSetpoint = aziPID.getSetpoint();
            motorDebugStatus.eleSetpoint = elePID.getSetpoint();

            motorDebugStatus.aziSpeed = aziScaled;
            motorDebugStatus.eleSpeed = eleScaled;

            xSemaphoreGive(motorDebugMutex);
        }

        // set the speed equal to "how far" the pid says we are from the correct position
        // todo replace with actual speed calculation
        azi.setSpeed((std::int16_t)aziScaled);
        ele.setSpeed((std::int16_t)eleScaled);

        xTaskDelayUntil(&lastWake, pdMS_TO_TICKS(config::encoder::sampleTimeMs));
    }
}