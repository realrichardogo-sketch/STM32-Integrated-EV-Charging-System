# CMake toolchain file: STM32G474RE (Arm Cortex-M4F, single-precision FPv4-SP FPU).
# Used ONLY for the portability check of the hardware-independent control library.
# No STM32 HAL, no CMSIS, no startup code, no linking: the library is built as a static archive.
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

set(CMAKE_C_COMPILER arm-none-eabi-gcc)
set(CMAKE_AR arm-none-eabi-ar)
set(CMAKE_RANLIB arm-none-eabi-ranlib)
set(P2_ARM_NM arm-none-eabi-nm)
set(P2_ARM_SIZE arm-none-eabi-size)

# Bare-metal toolchain cannot link a test executable without startup files.
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

set(P2_CM4F_FLAGS "-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -ffunction-sections -fdata-sections")
set(CMAKE_C_FLAGS_INIT "${P2_CM4F_FLAGS}")

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
