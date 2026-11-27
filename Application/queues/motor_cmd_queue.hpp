#pragma once

#include <cstdint>

#include "stuPID/stuPID.hpp"
#include "encoder/encoder_tasks.hpp"

struct MotorCommand
{
    enum class Type
    {
        SetPoint,
        SetAziPID,
        SetElePID,
        Calibrate
    };

    Type type;

    union
    {
        EncoderPosition position;
        PIDConfig pid;
    };
};

void createMotorCommandQueue(void);

bool motorCommandQueueSend(const MotorCommand& command);

bool motorCommandQueueRecieve(MotorCommand& command);


