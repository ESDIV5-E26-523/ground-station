#include "stuPID.hpp"

#include <algorithm>

/// @brief Initalizes the controll with given bounds and samplerate, optional paramters
/// @param min minimum output
/// @param max maxmimum output
/// @param T_s Sample period in ms
/// @param Kp Proportional parameter
/// @param Ki Integral parameter
/// @param Kd Derivative parameter
stuPID::stuPID(
    double min,
    double max,
    std::uint32_t T_s,
    double Kp,
    double Ki,
    double Kd
) : _outMin(min),
    _outMax(max),
    _T_s(T_s),
    _Kp(Kp),
    _Ki(Ki),
    _Kd(Kd),
    _I(0)
{

}

void stuPID::setParam(double Kp, double Ki, double Kd)
{
    _Kp = Kp;
    _Ki = Ki;
    _Kd = Kd;
}

/// @brief Sets the setpoint
/// @param input The state we want the system to be in, e.g a target position, speed, something like that.
void stuPID::setPoint(double point)
{
    _setpoint = point;
}

/// @brief Gets the output
/// @return The output variable within specified bounds determined by the controller
double stuPID::getOutput(void) const
{
    return _output;
}

double stuPID::getSetpoint(void) const
{
    return _setpoint;
}

/// @brief computes what the output should be, given the current positions
/// @param current The current state of the system, e.g posistion, speed, something like that 
/// @return The output variable
double stuPID::compute(double current)
{
    double error = _setpoint - current;

    // Terms
    double P = _Kp * error;
    double dI = _Ki * error * ((double)_T_s/(1000.0));
    double D = -_Kd * (current - _lastState) / ((double)_T_s/(1000.0));

    double result = P + (dI + _I) + D;
    
    _I += dI;
    if (_Ki != 0)
    {
        double lower = std::max(_I, _outMin/(_Ki * _IPercentBound));
        double upper = _outMax/(_Ki*_IPercentBound);
        _I = std::min(upper, lower);
    }

    _lastState = current;
    _output = std::min(std::max(result, _outMin), _outMax);
    return _output;
}

/*********
 * Cat-gpt, made the following diagram cause why not... 
 *  ／l、
 *（ﾟ､ ｡７_
 *  l、ﾞ~ ヽ
 *  じしf_, )ノ 
                 +------------------+
                 |   Setpoint       |
                 +------------------+
                           |
                           v
                     +-----------+
                     |   Error   |  <- Error = setpoint - current_state
                     +-----------+
                           |
          +----------------+----------------+
          |                |                |
          v                v                v
      +-------+        +---------+      +-----------+
      |   P   |        |   I     |      |    D      |
      | K[0]* |        | K[1]*e* |      | -K[2]*(Δs)/T_s |
      | error |        | dt      |      |           |
      +-------+        +---------+      +-----------+
          |                |                |
          +--------+-------+----------------+
                   |
                   v
             +-----------+
             | Candidate |
             |  Result   |  <- P + (I+dI) + D
             +-----------+
                   |
           +-------+-------+
           | Check Output  |
           | Saturation    |
           +-------+-------+
                   |
         +---------+---------+
         | Clamp to Out_bounds |
         +-------------------+
                   |
                   v
               +-------+
               |Output |
               +-------+
****/