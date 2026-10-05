#pragma once

#include <cstdint>

struct EncoderPosition
{
    std::int32_t azi;
    std::int32_t ele;
};

void setupEncoder(void);

EncoderPosition getEncoderPosition();