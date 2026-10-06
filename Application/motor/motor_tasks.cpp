#include "motor_tasks.hpp"

#include "stdio.h"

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
    motor azi({
        .pwmForwardPin  = config::motor::AZI_F_PWM,
        .enForwardPin   = config::motor::AZI_F_EN,
        .pwmReversePin  = config::motor::AZI_R_PWM,
        .enReversePin   = config::motor::AZI_R_EN,
        .frequency      = config::motor::PWM_FREQ,
    });
    motor ele({
        .pwmForwardPin  = config::motor::ELE_F_PWM,
        .enForwardPin   = config::motor::ELE_F_EN,
        .pwmReversePin  = config::motor::ELE_R_PWM,
        .enReversePin   = config::motor::ELE_R_EN,
        .frequency      = config::motor::PWM_FREQ,
    });

    // magic values for now
    // todo get these values from motor::_wrap
    stuPID aziPID({
        .min = -1999,
        .max = 1999,
        .T_s = config::encoder::sampleTimeMs,
        .pid = {
            .Kp = config::motor::AZI_KP,
            .Ki = config::motor::AZI_KI,
            .Kd = config::motor::AZI_KD,
        },
    });

    stuPID elePID({
        .min = -1999,
        .max = 1999,
        .T_s = config::encoder::sampleTimeMs,
        .pid = {
            .Kp = config::motor::ELE_KP,
            .Ki = config::motor::ELE_KI,
            .Kd = config::motor::ELE_KD,
        },
    });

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
                aziPID.setParam({
                        .Kp = command.pid.Kp,
                        .Ki = command.pid.Ki,
                        .Kd = command.pid.Kd,
                    });
                break;

            case MotorCommand::Type::SetElePID:
                elePID.setParam({
                        .Kp = command.pid.Kp,
                        .Ki = command.pid.Ki,
                        .Kd = command.pid.Kd,
                    });
                break;
            }
        }

        EncoderPosition currentPos = getEncoderPosition();

        double aziResult = aziPID.compute(currentPos.azi);
        double eleResult = elePID.compute(currentPos.ele);

        if (xSemaphoreTake(motorDebugMutex, 0) == pdTRUE)
        {
            motorDebugStatus.aziPosition = currentPos.azi;
            motorDebugStatus.elePosition = currentPos.ele;

            motorDebugStatus.aziOutput = aziResult;
            motorDebugStatus.eleOutput = eleResult;

            motorDebugStatus.aziSetpoint = aziPID.getSetpoint();
            motorDebugStatus.eleSetpoint = elePID.getSetpoint();

            xSemaphoreGive(motorDebugMutex);
        }

        // set the speed equal to "how far" the pid says we are from the correct position
        // todo replace with actual speed calculation
        azi.setSpeed((std::int16_t)aziResult);
        ele.setSpeed((std::int16_t)eleResult);

        xTaskDelayUntil(&lastWake, pdMS_TO_TICKS(config::encoder::sampleTimeMs));
    }
}