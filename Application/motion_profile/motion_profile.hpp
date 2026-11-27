#pragma once


#include <cstdint>
#include <tuple>


class motion_profile
{
private:
    double _maxVelocity;
    double _maxAcceleration;
    double _dT;

    double _setpoint;
    double _velocity;
    double _position;
public:
    struct InitParam
    {
        double maxVelocity;
        double maxAcceleration;
        double dT;
    };

    motion_profile(motion_profile::InitParam init);
    void reset(double position);
    void setPoint(double point);

    std::tuple<double, double> getOutput(void) const;
    double getSetpoint(void) const;
    std::tuple<double, double> compute(void);

};

double vel2pwm(double velocity, double velAtFullPwm);


