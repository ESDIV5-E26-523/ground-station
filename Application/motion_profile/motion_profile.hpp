#pragma once


#include <cstdint>
#include <tuple>


class motion_profile
{
private:
    double _maxVelocity;
    double _maxAcceleration;
    std::uint32_t _dT;

    double _setpoint;
    double _velocity;
    double _position;
public:
    struct InitParam
    {
        double maxVelocity;
        double maxAcceleration;
        std::uint32_t dT;
    };

    motion_profile(motion_profile::InitParam init);

    void setPoint(double point);

    std::tuple<double, double> getOutput(void) const;
    double getSetpoint(void) const;
    std::tuple<double, double> compute(void);

};

double vel2pwm(double velocity);