#include "motion_profile.hpp"

#include <cmath>
#include <algorithm>


motion_profile::motion_profile(motion_profile::InitParam init)
  : _maxVelocity(init.maxVelocity),
    _maxAcceleration(init.maxAcceleration),
    _dT(init.dT),
    _setpoint(0),
    _velocity(0),
    _position(0)

{

}

void motion_profile::setPoint(double point)
{
    _setpoint = point;
}

std::tuple<double, double> motion_profile::getOutput(void) const
{
    return std::tuple<double, double> {_position, _velocity};
}

double motion_profile::getSetpoint(void) const
{
    return _setpoint;
}

std::tuple<double, double> motion_profile::compute(void)
{
    double error = _setpoint - _position;
    double distance = std::abs(error);

    // Get the sign of the error - used to determine which way to accelerate
    double direction = std::signbit(error) ? -1.0 : 1.0;

    if (distance < 0.05 && std::abs(_velocity) < 0.02)
    {
        _position = _setpoint;
        _velocity = 0.0;
        return std::tuple<double, double> {_position, _velocity};
    }

    double brakeVelocity = std::sqrt(2 * _maxAcceleration * distance);

    double desiredVelocity = direction * std::min(
        _maxVelocity,
        brakeVelocity
    );

    double desiredDeltaV = desiredVelocity - _velocity;
    double maxDeltaV = _maxAcceleration * (_dT/1000);

    double deltaV = std::max(-maxDeltaV, std::min(maxDeltaV, desiredDeltaV));

    double oldVelocity = _velocity;

    _velocity += deltaV;

    _position += (
        (oldVelocity + _velocity) / 2
    ) * (_dT/1000);

    return std::tuple<double, double> {_position, _velocity};
}

// This function is made with the magickest of values
// found by making a linear function between pwm 250 = vel 0
// and pwm 1999 = vel 1.55
double vel2pwm(double velocity, double velAtFullPwm)
{
    constexpr double PWM_MIN = 250.0, PWM_MAX = 1999.0;
    const double slope = (PWM_MAX - PWM_MIN) / velAtFullPwm;

    const double speed = std::abs(velocity);
    if (speed < 0.02 * velAtFullPwm) return 0.0;    // must stay above the profile's snap threshold
    return std::copysign(std::min(PWM_MIN + slope * speed, PWM_MAX), velocity);
} 

void motion_profile::reset(double position)
{
    _position = position;
    _setpoint = position;
    _velocity = 0.0;
}