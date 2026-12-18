#include "easycom.hpp"
#include "hardware/timer.h"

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

// EASYCOMM II commands
void cmd_azimuth(const char* arg, size_t len);
void cmd_elevation(const char* arg, size_t len);

void cmd_moveLeft(const char* arg, size_t len);
void cmd_moveRight(const char* arg, size_t len);
void cmd_moveUp(const char* arg, size_t len);
void cmd_moveDown(const char* arg, size_t len);

void cmd_stopAzimuth(const char* arg, size_t len);
void cmd_stopElevation(const char* arg, size_t len);

void cmd_getVersion(const char* arg, size_t len);


// Custom commands

void cmd_stopAll(const char* arg, size_t len);

void cmd_homeMotors(const char* arg, size_t len);
void cmd_calibrate(const char* arg, size_t len);

void cmd_setAzimuthPID(const char* arg, size_t len);
void cmd_setElevationPID(const char* arg, size_t len);

void cmd_enterDebug(const char* arg, size_t len);
void cmd_exitDebug(const char* arg, size_t len);

void cmd_logAzimuth(const char* arg, size_t len);
void cmd_logElevation(const char* arg, size_t len);

void cmd_listCommands(const char* arg, size_t len);
void cmd_notImplemented(const char* arg, size_t len);

void cmd_getPosition(const char*, size_t len);

void cmd_getCounts(const char*, size_t len);
void cmd_azimuthCounts(const char* arg, size_t len);
void cmd_elevationCounts(const char* arg, size_t len);



using CommandFunc = void (*)(const char* arg, std::size_t len);

struct Command
{
    const char* cmd;
    CommandFunc func;
};

//! Due to the (lazy) way the command handler is implemented, the command table must be sorted from longest command to shortest
constexpr std::array cmdTable{
    // Custom commands
    Command{"GET_POS", cmd_getPosition}, // See function
    Command{"GET_CNT", cmd_getCounts}, // Get everything
    Command{"STOP", cmd_stopAll},    // Stop Azimuth and Elevation
    Command{"HOME", cmd_homeMotors},        // Move both axes to zero position
    Command{"HELP", cmd_listCommands},      // Print all implemented commands
    Command{"SDBG", cmd_exitDebug},         // Stop Debugging task
    Command{"DBG", cmd_enterDebug},         // Start Debugging task
    Command{"PAZ", cmd_setAzimuthPID},     // Set PID Parameters for EL
    Command{"PEL", cmd_setElevationPID},     // Set PID parameters for AZ
    Command{"CAL", cmd_calibrate},          // Reset encoder position, call when at 0,0
    Command{"LAZ", cmd_logAzimuth},         // move while logging
    Command{"LEL", cmd_logElevation},       // move while logging
    Command{"AZC", cmd_azimuthCounts},      // Move specific counts for AZ
    Command{"ELC", cmd_elevationCounts},    // Move specific counts for EL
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


void cmd_getPosition(const char*, size_t len)
{
    if (len != 0)
    {
        printf("ERR,GET_POS_ARGUMENT\n");
        return;
    }

    const EncoderPosition pos = getEncoderPosition();
    const auto tUs = time_us_64();

    const double az = (double)pos.azi / (double)config::encoder::AZI_PULSE_PER_DEG; 
    const double el = (double)pos.ele / (double)config::encoder::ELE_PULSE_PER_DEG;

    printf("POS,%llu,%.3f,%.3f\n", //BTW only needs to be 1 digit precision (i.e. ff.f), as that is what the command can give
           static_cast<unsigned long long>(tUs), az, el);
}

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

void cmd_getCounts(const char*, size_t len)
{
    if (len != 0) { printf("ERR,GET_CNT_ARGUMENT\n"); return; }
    const EncoderPosition pos = getEncoderPosition();
    printf("CNT,%llu,%ld,%ld\n", static_cast<unsigned long long>(time_us_64()),
           (long)pos.azi, (long)pos.ele);
}

void cmd_azimuthCounts(const char* arg, size_t len)
{
    if (len == 0) { printf("ERR,AZC_ARGUMENT\n"); return; }
    setPoint.azi = (std::int32_t)std::atol(arg);
    MotorCommand cmd = { .type = MotorCommand::Type::SetPoint, .position = setPoint };
    motorCommandQueueSend(cmd);
}

void cmd_elevationCounts(const char* arg, size_t len)
{
    if (len == 0) { printf("ERR,ELC_ARGUMENT\n"); return; }
    setPoint.ele = (std::int32_t)std::atol(arg);
    MotorCommand cmd = { .type = MotorCommand::Type::SetPoint, .position = setPoint };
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

// Just resets encoder values for now
void cmd_calibrate(const char* arg, size_t len)
{
    setPoint.ele = 0;
    setPoint.azi = 0;
    MotorCommand cmd = {
        .type = MotorCommand::Type::Calibrate
    };
    // yes i know this might fail, but the motor consumer task should be that much faster
    // I will buy 1 (one) beer if im proven wrong here
    motorCommandQueueSend(cmd);
}

void cmd_setAzimuthPID(const char* arg, size_t len)
{
    if (len != 17) // bad solution, but works.
    {
        printf("wrong amount of arguments, got %u\n", len);
        printf("Usage: 'PAZpp.pp,ii.ii,dd.dd'\n");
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
    if (len != 17)//Again, poor implementation but works. 
    {
        printf("wrong amount of arguments, got %u\n", len);
        printf("Usage: 'PELpp.pp,ii.ii,dd.dd'\n");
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

void cmd_logAzimuth(const char* arg, size_t len)
{
    if (setupLogging())
    {
        printf("Starting logging of azimuth\n");
    }
    else
    {
        printf("failed\n");
        return;
    }
    cmd_azimuth(arg, len);
}


void cmd_logElevation(const char* arg, size_t len)
{
    if (setupLogging())
    {
        printf("Starting logging of elevation\n");
    }
    else
    {
        printf("failed\n");
        return;
    }
    cmd_elevation(arg, len);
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
