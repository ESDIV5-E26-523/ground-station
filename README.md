# Ground Station code
Code for the mcu side of the ground station

## Setup
First clone the repo using `--recurse-submodules` to also get the FreeRTOS Kernel

If you cloned without it run the following command from the project root, to pull the submodule:
```bash
git submodule update --init --recursive
```
It is also important to have Ninja installed for CMake, this can be done with winget, using the command: "winget install Ninja-build.Ninja"

## Usage
For manual control (direct connection over usb serial to the pi pico) you need some sort of serial monitor (I reccomend picocom).
No matter what type you use, it and your terminal must support ANSI escape codes if you want to use the debug features.

Open a connection to the pico (replace `/dev/ttyACM0` with the serial port you are using):
```bash
picocom /dev/ttyACM0 --echo
```

### Homing and Calibration
As the encoders used for the ground station are relative encoders, the controller has no idea about its orientation at startup.
You have some options for getting the GS to a known state:
- Manually move the azimuth such that the antenna points towards north, then move the elevation to 0 (straight up)  
    Then call `CAL` to set encoder values to 0
- Call `HOME` to perform automatic homing of the GS axes (this currently only works with elevation)

### EL
Enter a new absolute elevation angle in degrees.
0 is straight up, negative angles are towards the front (where the cable boxes are located).
Positive angles are the other way (duh)

### AZ
Enter a new absolute azimuth angle in degrees.
Positive angles are clockwise (seen from the top of the base) away from zero (north).
Negative angles are counter-clockwise (seen from the top of the base) away from zero (north).

run `HELP` to see all available commands

## Roadmap
Some things that i know right now that needs to be implemented:

- [x] FreeRTOS for real time shenanigans
- [x] Output PWM to control motor speed
- [x] Read rotary encoder to get motor position
- [x] PID controller to get to a given position
- [x] Set target AZI/ELE over Serial
    - [ ] Implement EASYCOM standard [see github](https://github.com/aausat/cansat_antenna_arm/blob/main/ESP-firmware/src/task_serial.cpp)
- [x] Update PID parameters over Serial
- [ ] Store PID parameters in non-volatile memory
- [x] Serial Debug task
- [ ] Plenty more i presume


# Sources

## Places i have stolen code from
- [Dr. Jon Durrant: pico 2 experiments](https://github.com/jondurrant/RPIPico2-Exp/tree/main/examples/FreeRTOSBlink)
    Initial FreeRTOS config and `idleMemory.c`
- [Malthe Sennels: cansat antenna arm](https://github.com/aausat/cansat_antenna_arm/blob/main/ESP-firmware)
    Start of logic, and especially `stuPID`

## Other Sources and good stuff
- [How to setup FreeRTOS for RP2350](https://forums.raspberrypi.com/viewtopic.php?t=378428)
- [FreeRTOS RP2040 Port](https://github.com/FreeRTOS/FreeRTOS-Kernel/blob/main/portable/ThirdParty/GCC/RP2040/README.md)
    Initial how to use