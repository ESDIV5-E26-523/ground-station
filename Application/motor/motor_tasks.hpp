#pragma once

struct MotorDebugStatus
{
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