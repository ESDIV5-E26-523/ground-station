#pragma once
#include <cstdint>
#include "FreeRTOS.h"
#include "queue.h"

struct MotorDebugStatus
{
    std::uint64_t t_us;

    double aziPidSetpoint;
    double elePidSetpoint;
    
    double aziProfileSetpoint;
    double eleProfileSetpoint;

    double aziPosition;
    double elePosition;

    double aziPwm;
    double elePwm;

    
};

void setupMotor(void);
void homeMotors(void);

bool getMotorDebugStatus(MotorDebugStatus& status);

QueueHandle_t getMotorLogQueue();