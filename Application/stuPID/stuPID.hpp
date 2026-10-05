#pragma once
/*=================================================
* stuPID, another PID.... 
* Code and knowlegde most graciously stolen from:
* - Lasse Værum
* - David Sechardes
* Thx you guys <3
* xoxo Malthe
* That and the beautiful diagrams was then stolen by me <3
* xoxo Jacob
*==================================================
*/

#include <cstdint>

struct PIDConfig
{
    double Kp;
    double Ki;
    double Kd;
};


class stuPID
{
private:
    double _output;
    double _outMin;
    double _outMax;
    double _IBound = 100;
    double _Kp;
    double _Ki;
    double _Kd;
    double _setpoint; // point we want to be at
    double _lastState; // last error
    std::uint32_t _T_s; // sample period in ms
    double _IPercentBound = 0.2;
    double _I;

public:
    stuPID(
        double min,
        double max,
        std::uint32_t T_s,
        double Kp=1.0,
        double Ki=0.5,
        double Kd=0.0
    );

    void setParam(
        double Kp,
        double Ki,
        double Kd
    );
    void setPoint(double point);

    double getOutput(void) const;
    double getSetpoint(void) const;
    double compute(double current);
};