#pragma once

struct MotorDebugStatus
{
    double aziSetpoint;
    double eleSetpoint;

    double aziPosition;
    double elePosition;

    double aziOutput;
    double eleOutput;
};

void setupMotor(void);

bool getMotorDebugStatus(MotorDebugStatus& status);