#include "easycom.hpp"

#include <array>
#include <cstring>
#include <cstdint>
#include <cstdlib>

#include "stdio.h"

#include "encoder/encoder_tasks.hpp"
#include "motor/motor_tasks.hpp"
#include "queues/motor_cmd_queue.hpp"
#include "serial/debug_tasks.hpp"
#include "config.hpp"

/*
The communication protocol, see https://github.com/aausat/C3-351-yagi-control/blob/hamlib/ESP32/GS_easycomm2_controller/GS_easycomm2_controller.ino

RPI <-> PICO2 uses the easycomm2 standard for communication (see https://jensd.dk/doc/yaesu/ for explanation).
The following commands are implemented:
Command             Meaning                     Parameters
-------             --------                    --------
AT                  AutoTrack (AAU GS only)     satID - int of length 5 eg.32788 AKA AAUSAT II
SAT                 Stop Auto Tracking (only works when AT has been called)

AZ                  Azimuth                     number - 1 decimal place (XXX.X)
EL                  Elevation                   number - 1 decimal place (YYY.Y)

ML                  Move left                   
MR                  Move right
MU                  Move up
MD                  Move down
SA                  Stop azimuth
SE                  Stop elevation

VE                  Request version
AC                  Automaticaly Calibrate min. and max. voltage values read from AZ and EL potentiometers on motors
PP                  Print Position of antenna in AZ and EL

PAZ                 Update Azimuth PID params   Kp, Ki, Kd - 2 decimal places (pp.pp), (ii.ii), (dd.dd)
PEL                 Update Elevation PID params Kp, Ki, Kd - 2 decimal places (pp.pp), (ii.ii), (dd.dd)
DBG                 Enter debug mode
SDBG                Exit debug mode
HH                  Print all valid commands
*/


void cmd_azimuth(const char* arg, size_t len);
void cmd_elevation(const char* arg, size_t len);

void cmd_moveLeft(const char* arg, size_t len);
void cmd_moveRight(const char* arg, size_t len);
void cmd_moveUp(const char* arg, size_t len);
void cmd_moveDown(const char* arg, size_t len);

void cmd_stopAzimuth(const char* arg, size_t len);
void cmd_stopElevation(const char* arg, size_t len);

void cmd_getVersion(const char* arg, size_t len);


void cmd_stopAll(const char* arg, size_t len);

void cmd_homeMotors(const char* arg, size_t len);

void cmd_printPosition(const char* arg, size_t len);


void cmd_setAzimuthPID(const char* arg, size_t len);
void cmd_setElevationPID(const char* arg, size_t len);

void cmd_enterDebug(const char* arg, size_t len);
void cmd_exitDebug(const char* arg, size_t len);

void cmd_listCommands(const char* arg, size_t len);

void cmd_notImplemented(const char* arg, size_t len);


using CommandFunc = void (*)(const char* arg, std::size_t len);

struct Command
{
    const char* cmd;
    CommandFunc func;
};

//! Due to the (lazy) way the command handler is implemented, the command table must be sorted from longest command to shortest
constexpr std::array cmdTable{
    // Custom commands
    Command{"STOP", cmd_stopAll},    // Stop Azimuth and Elevation
    Command{"HOME", cmd_homeMotors},        // Move both axes to zero position
    Command{"HELP", cmd_listCommands},      // Print all implemented commands
    Command{"SDBG", cmd_exitDebug},         // Stop Debugging task
    Command{"DBG", cmd_enterDebug},         // Start Debugging task
    Command{"PID", cmd_notImplemented},     // Set PID Parameters


    // EASYCOMM II
    Command{"AZ", cmd_azimuth},      // Azimuth		        number - 1 decimal place (XXX.X)
    Command{"EL", cmd_elevation},    // Elevation		    number - 1 decimal place (YYY.Y)

    Command{"UP", cmd_notImplemented},  // Uplink freq		    in Hertz
    Command{"DN", cmd_notImplemented},  // Downlink freq	    in Hertz
    Command{"DM", cmd_notImplemented},  // Downlink Mode	    ascii, eg SSB, FM
    Command{"UM", cmd_notImplemented},  // Uplink Mode		    ascii, eg SSB, FM
    Command{"DR", cmd_notImplemented},  // Downlink Radio	    number
    Command{"UR", cmd_notImplemented},  // Uplink Radio		    number

    Command{"ML", cmd_moveLeft},  // Move Left
    Command{"MR", cmd_moveRight},  // Move Right
    Command{"MU", cmd_moveUp},  // Move Up
    Command{"MD", cmd_moveDown},  // Move Down

    Command{"SA", cmd_stopAzimuth},  // Stop azimuth moving
    Command{"SE", cmd_stopElevation},  // Stop elevation moving

    Command{"AO", cmd_notImplemented},  // AOS
    Command{"LO", cmd_notImplemented},  // LOS
    Command{"OP", cmd_notImplemented},  // Set output		    number
    Command{"IP", cmd_notImplemented},  // Read an input		number
    Command{"AN", cmd_notImplemented},  // Read analogue input	number

    Command{"ST", cmd_notImplemented},  // Set time		        YY:MM:DD:HH:MM:SS
    Command{"VE", cmd_getVersion},      // Request Version
};


EncoderPosition setPoint = {0,0};

void cmd_azimuth(const char* arg, size_t len)
{
    if (len == 0)
    {
        EncoderPosition pos = getEncoderPosition();
        double azi = (double)pos.azi / (double)config::encoder::AZI_PULSE_PER_DEG;
        printf("AZ%.1f\n", azi);
        return;
    }

    double newAzimuth = std::atof(arg);
    setPoint.azi = (std::int32_t)(newAzimuth*config::encoder::AZI_PULSE_PER_DEG);
    MotorCommand cmd = {
        .type = MotorCommand::Type::SetPoint,
        .position = setPoint,
    };
    // yes i know this might fail, but the motor consumer task should be that much faster
    // I will buy 1 (one) beer if im proven wrong here
    motorCommandQueueSend(cmd);
}

void cmd_elevation(const char* arg, size_t len)
{
    if (len == 0)
    {
        EncoderPosition pos = getEncoderPosition();
        double ele = (double)pos.ele / (double)config::encoder::ELE_PULSE_PER_DEG;
        printf("EL%.1f\n", ele);
        return;
    }

    double newElevation = std::atof(arg);
    setPoint.ele = (std::int32_t)(newElevation*config::encoder::ELE_PULSE_PER_DEG);
    MotorCommand cmd = {
        .type = MotorCommand::Type::SetPoint,
        .position = setPoint,
    };
    // yes i know this might fail, but the motor consumer task should be that much faster
    // I will buy 1 (one) beer if im proven wrong here
    motorCommandQueueSend(cmd);
}

//! BAD implementation for now
// set setpoint = to -200deg or currentpos -40 deg
void cmd_moveLeft(const char* arg, size_t len)
{
    EncoderPosition pos = getEncoderPosition();
    if ( pos.azi < -160 * config::encoder::AZI_PULSE_PER_DEG )
    {
        setPoint.azi = pos.azi - 40 * config::encoder::AZI_PULSE_PER_DEG;
    }
    else
    {
        setPoint.azi = -200 * config::encoder::AZI_PULSE_PER_DEG;
    }

    MotorCommand cmd = {
        .type = MotorCommand::Type::SetPoint,
        .position = setPoint,
    };
    // yes i know this might fail, but the motor consumer task should be that much faster
    // I will buy 1 (one) beer if im proven wrong here
    motorCommandQueueSend(cmd);
}
//! BAD implementation for now
// set setpoint = to +200deg or currentpos +40 deg
void cmd_moveRight(const char* arg, size_t len)
{
    EncoderPosition pos = getEncoderPosition();
    if ( pos.azi > 160 * config::encoder::AZI_PULSE_PER_DEG )
    {
        setPoint.azi = pos.azi + 40 * config::encoder::AZI_PULSE_PER_DEG;
    }
    else
    {
        setPoint.azi = 200 * config::encoder::AZI_PULSE_PER_DEG;
    }
    
    MotorCommand cmd = {
        .type = MotorCommand::Type::SetPoint,
        .position = setPoint,
    };
    // yes i know this might fail, but the motor consumer task should be that much faster
    // I will buy 1 (one) beer if im proven wrong here
    motorCommandQueueSend(cmd);
}
//! BAD implementation for now
// set setpoint = to +95deg
void cmd_moveUp(const char* arg, size_t len)
{
    setPoint.ele = 95 * config::encoder::ELE_PULSE_PER_DEG;
    
    MotorCommand cmd = {
        .type = MotorCommand::Type::SetPoint,
        .position = setPoint,
    };
    // yes i know this might fail, but the motor consumer task should be that much faster
    // I will buy 1 (one) beer if im proven wrong here
    motorCommandQueueSend(cmd);
}
//! BAD implementation for now
// set setpoint = to -95deg
void cmd_moveDown(const char* arg, size_t len)
{
    setPoint.ele = -95 * config::encoder::ELE_PULSE_PER_DEG;
    
    MotorCommand cmd = {
        .type = MotorCommand::Type::SetPoint,
        .position = setPoint,
    };
    // yes i know this might fail, but the motor consumer task should be that much faster
    // I will buy 1 (one) beer if im proven wrong here
    motorCommandQueueSend(cmd);
}

void cmd_stopAzimuth(const char* arg, size_t len)
{
    EncoderPosition pos = getEncoderPosition();
    setPoint.azi = pos.azi;
    MotorCommand cmd = {
        .type = MotorCommand::Type::SetPoint,
        .position = setPoint,
    };
    // yes i know this might fail, but the motor consumer task should be that much faster
    // I will buy 1 (one) beer if im proven wrong here
    motorCommandQueueSend(cmd);
}

void cmd_stopElevation(const char* arg, size_t len)
{
    EncoderPosition pos = getEncoderPosition();
    setPoint.ele = pos.ele;
    MotorCommand cmd = {
        .type = MotorCommand::Type::SetPoint,
        .position = setPoint,
    };
    // yes i know this might fail, but the motor consumer task should be that much faster
    // I will buy 1 (one) beer if im proven wrong here
    motorCommandQueueSend(cmd);
}


void cmd_getVersion(const char* arg, size_t len)
{
    printf("VEpico_gs,%u.%u.%u\n", config::version::mayor, config::version::minor, config::version::bugfix);
}

void cmd_stopAll(const char* arg, size_t len)
{
    cmd_stopElevation(arg, len);
    cmd_stopAzimuth(arg, len);
}

void cmd_homeMotors(const char* arg, size_t len)
{
    homeMotors();
}

void cmd_setAzimuthPID(const char* arg, size_t len)
{
    if (len != 17)
    {
        printf("wrong amount of arguments, got %u\n", len);
        printf("Usage: 'PAZpp.pp ii.ii dd.dd'\n");
        return;
    }

    char buffer[6];
    memcpy(buffer, arg + 0, 5);
    buffer[5] = '\0';
    double kp = std::atof(buffer);

    memcpy(buffer, arg + 6, 5);
    buffer[5] = '\0';
    double ki = std::atof(buffer);

    memcpy(buffer, arg + 12, 5);
    buffer[5] = '\0';
    double kd = std::atof(buffer);

    printf("Kp: %f Ki: %f Kd: %f\n", kp, ki, kd);

    PIDConfig p = {
        .Kp = kp,
        .Ki = ki,
        .Kd = kd
    };
    MotorCommand cmd = {
        .type = MotorCommand::Type::SetAziPID,
        .pid = p
    };
    // yes i know this might fail, but the motor consumer task should be that much faster
    // I will buy 1 (one) beer if im proven wrong here
    motorCommandQueueSend(cmd);
}

void cmd_setElevationPID(const char* arg, size_t len)
{
    if (len != 17)
    {
        printf("wrong amount of arguments, got %u\n", len);
        printf("Usage: 'PELpp.pp ii.ii dd.dd'\n");
        return;
    }

    char buffer[6];
    memcpy(buffer, arg + 0, 5);
    buffer[5] = '\0';
    double kp = std::atof(buffer);

    memcpy(buffer, arg + 6, 5);
    buffer[5] = '\0';
    double ki = std::atof(buffer);

    memcpy(buffer, arg + 12, 5);
    buffer[5] = '\0';
    double kd = std::atof(buffer);

    printf("Kp: %f Ki: %f Kd: %f\n", kp, ki, kd);

    PIDConfig p = {
        .Kp = kp,
        .Ki = ki,
        .Kd = kd
    };
    MotorCommand cmd = {
        .type = MotorCommand::Type::SetElePID,
        .pid = p
    };
    // yes i know this might fail, but the motor consumer task should be that much faster
    // I will buy 1 (one) beer if im proven wrong here
    motorCommandQueueSend(cmd);
}

void cmd_printPosition(const char* arg, size_t len)
{
    EncoderPosition pos = getEncoderPosition();
    double ele = (double)pos.ele / (double)config::encoder::ELE_PULSE_PER_DEG;
    double azi = (double)pos.azi / (double)config::encoder::AZI_PULSE_PER_DEG;
    printf("Raw encoder: EL: %i   AZ: %i\n", pos.ele, pos.azi);
    printf("Angles:      EL: %.1f   AZ: %.1f\n", ele, azi);
}


void cmd_enterDebug(const char* arg, size_t len)
{
    if (setupDebug())
    {
        printf("entering debug\n");
    }
    else
    {
        printf("debug already active\n");
    }
}

void cmd_exitDebug(const char* arg, size_t len)
{
    if (deleteDebug())
    {
        printf("exiting debug\n");
    }
    else
    {
        printf("debug already deactive\n");
    }
}

void cmd_listCommands(const char* arg, size_t len)
{
    printf("possible commands:\n");
    for (size_t i = 0; i < cmdTable.size(); i++)
    {
        if (cmdTable[i].func == cmd_notImplemented)
        {
            printf("%s - not implemented\n", cmdTable[i].cmd);
            continue;
        }
        printf("%s\n", cmdTable[i].cmd);
    }
}

void cmd_notImplemented(const char* arg, size_t len)
{
    printf("command is not implemented yet\n");
}

//! this function will change input, as strtok changes its inputs
// This function splits input based on spaces and then for each substring,
// Checks if it matches a command, and then executes that command
void handleInput(char* input, std::size_t inputLength)
{
    char* token = std::strtok(input, " ");

    while (token != NULL)
    {
        bool broke = false;
        std::size_t tokenLen = std::strlen(token);
        for (size_t i = 0; i < cmdTable.size(); i++)
        {
            std::size_t cmdLen = std::strlen(cmdTable[i].cmd);
            if (tokenLen >= cmdLen &&
                std::strncmp(cmdTable[i].cmd, token, cmdLen) == 0)
            {
                cmdTable[i].func(token + cmdLen, tokenLen - cmdLen);
                broke = true;
                break;
            }
        }
        if (!broke)
        {
            printf("unknown command, try 'HELP'\n");
        }

        token = strtok(NULL, " ");
    }
}