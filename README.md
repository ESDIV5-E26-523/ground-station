# Ground Station code
Code for the mcu side of the ground station

## Setup
First clone the repo using `--recurse-submodules` to also get the FreeRTOS Kernel

If you cloned without it run the following command from the project root, to pull the submodule:
```bash
git submodule update --init --recursive
```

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
- [ ] Serial Debug task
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