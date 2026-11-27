#include "motor_tasks.hpp"

#include <algorithm>

#include "stdio.h"

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#include "motor/motor.hpp"
#include "encoder/encoder_tasks.hpp"
#include "stuPID/stuPID.hpp"
#include "motion_profile/motion_profile.hpp"
#include "queues/motor_cmd_queue.hpp"
#include "config.hpp"

void motorControlTask(void *p);
void motorEndstopTask(void *p);

namespace
{
    SemaphoreHandle_t motorDebugMutex;
    MotorDebugStatus motorDebugStatus;

    TaskHandle_t controlTask;
    TaskHandle_t endstopTask;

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
}

void setupMotor(void)
{
    printf("setting up Motor tasks\n");

    motorDebugMutex = xSemaphoreCreateMutex();

    
    xTaskCreate(
        motorControlTask,
        "MotorThread",
        config::task::motor::stack,
        NULL,
        config::task::motor::priority,
        &controlTask
    );
}

void homeMotors(void)
{
    printf("Starting homing sequence\n");

    xTaskCreate(
        motorEndstopTask,
        "HomingThread",
        config::task::motor::stack,
        NULL,
        config::task::motor::priority,
        &endstopTask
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

void motorEndstopTask(void *p)
{

    // trackers for encoder position
    std::int32_t maxEle;
    std::int32_t minEle;

    // zero the position so we have a known starting point
    // This is not strictly neccesary, but i think its fine
    resetEncoderPosition();

    EncoderPosition pos;


    TickType_t lastWake = xTaskGetTickCount();

    // Home ELE in positive direction
    // Elevation has roughly 1950 encoder pulses between the endstops so this ensures we reach the endstop

    MotorCommand cmd = {
        .type = MotorCommand::Type::SetPoint,
        .position = {.azi = 0, .ele = 8400},
    };
    motorCommandQueueSend(cmd);

    while (1)
    {
        xTaskDelayUntil(&lastWake, pdMS_TO_TICKS(250)); // todo find a suitable delay to but here
        pos = getEncoderPosition();

        if (pos.ele == maxEle)
        {
            printf("endstop at %i\n", maxEle);
            break;
        }
        maxEle = pos.ele;
    }

    // Home ELE in negative direction
    // Elevation has roughly 1950 encoder pulses between the endstops so this ensures we reach the endstop
    // Also not strictly necessary to find both endstops, but it might come in handy ig
    
    cmd.position = {.azi = 0, .ele = maxEle - 8400};
    motorCommandQueueSend(cmd);

    while (1)
    {
        xTaskDelayUntil(&lastWake, pdMS_TO_TICKS(250)); // todo find a suitable delay to but here
        pos = getEncoderPosition();

        if (pos.ele == minEle)
        {
            printf("endstop at %i\n", minEle);
            break;
        }
        minEle = pos.ele;
    }

    // Calculate the midpoint and then move to it

    std::int32_t middleEle = (minEle + maxEle) / 2;

    cmd.position = {.azi = 0, .ele = middleEle};
    motorCommandQueueSend(cmd);

    while (1)
    {
        xTaskDelayUntil(&lastWake, pdMS_TO_TICKS(250)); // todo find a suitable delay to but here
        pos = getEncoderPosition();

        if (pos.ele == middleEle)
        {
            break;
        }
        middleEle = pos.ele;
    }

    // reset the encoders, the midpoint is now 0
    resetEncoderPosition();
    cmd.position = {.azi = 0, .ele = 0};
    motorCommandQueueSend(cmd);

    TaskHandle_t task = endstopTask;
    endstopTask = nullptr;

    vTaskDelete(task);
}

void motorControlTask(void *p)
{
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

    motion_profile aziProfile({
        .maxVelocity = config::motor::AZI_VEL_MAX,
        .maxAcceleration = config::motor::AZI_ACC_MAX,
        .dT = config::encoder::sampleTimeMs,
    });

    motion_profile eleProfile({
        .maxVelocity = config::motor::ELE_VEL_MAX,
        .maxAcceleration = config::motor::ELE_ACC_MAX,
        .dT = config::encoder::sampleTimeMs,
    });

    azi.init();
    ele.init();

    aziPID.setPoint(0);
    elePID.setPoint(0);

    aziProfile.setPoint(0);
    eleProfile.setPoint(0);

    TickType_t lastWake = xTaskGetTickCount();

    while(1)
    {
        MotorCommand command;
        while (motorCommandQueueRecieve(command))
        {
            switch (command.type)
            {
            case MotorCommand::Type::SetPoint:
                aziProfile.setPoint(command.position.azi);
                eleProfile.setPoint(command.position.ele);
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

            case MotorCommand::Type::Calibrate:
                    resetEncoderPosition();
                    aziProfile.reset(0);
                    eleProfile.reset(0);
                break;
            }
        }

        EncoderPosition currentPos = getEncoderPosition();

        // get target position and velocity predicted by the profiles
        std::tuple<double, double> aziTarget = aziProfile.compute();
        std::tuple<double, double> eleTarget = eleProfile.compute();

        // Set pid target position to the one the profile predicts
        aziPID.setPoint(std::get<0>(aziTarget));
        elePID.setPoint(std::get<0>(eleTarget));

        // calculate feedforward pwm based on predicted velocity
        double aziFfPwm = vel2pwm(std::get<1>(aziTarget), config::motor::AZI_VEL_FULL_PWM);
        double eleFfPwm = vel2pwm(std::get<1>(eleTarget), config::motor::ELE_VEL_FULL_PWM);

        // Fix the ff error with PID
        double aziPidPwm = aziPID.compute(currentPos.azi);
        double elePidPwm = elePID.compute(currentPos.ele);

        // Calculate final pwm value
        // Clamp it to the pwm range -1999 to 1999
        double aziPwm = std::max(-1999.0, std::min(1999.0, aziFfPwm + aziPidPwm));
        double elePwm = std::max(-1999.0, std::min(1999.0, eleFfPwm + elePidPwm));


        if (xSemaphoreTake(motorDebugMutex, 0) == pdTRUE)
        {
            motorDebugStatus.aziPosition = currentPos.azi;
            motorDebugStatus.elePosition = currentPos.ele;

            motorDebugStatus.aziPwm = aziPwm;
            motorDebugStatus.elePwm = elePwm;

            motorDebugStatus.aziPidSetpoint = aziPID.getSetpoint();
            motorDebugStatus.elePidSetpoint = elePID.getSetpoint();

            motorDebugStatus.aziProfileSetpoint = aziProfile.getSetpoint();
            motorDebugStatus.eleProfileSetpoint = eleProfile.getSetpoint();
            xSemaphoreGive(motorDebugMutex);
        }

        azi.setSpeed((std::int16_t)aziPwm);
        ele.setSpeed((std::int16_t)elePwm);

        xTaskDelayUntil(&lastWake, pdMS_TO_TICKS(config::encoder::sampleTimeMs));
    }
}