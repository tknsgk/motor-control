# CMake toolchain file for bare-metal ARM Cortex-M (GNU Arm Embedded toolchain).
#
# The compiler is taken from PATH, or from ARM_TOOLCHAIN_DIR if set
# (e.g. -DARM_TOOLCHAIN_DIR=/opt/arm-gnu-toolchain/bin).

set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

set(ARM_TOOLCHAIN_DIR "" CACHE PATH "Directory containing arm-none-eabi-gcc (empty: use PATH)")
if(ARM_TOOLCHAIN_DIR)
    set(_prefix "${ARM_TOOLCHAIN_DIR}/arm-none-eabi-")
else()
    set(_prefix "arm-none-eabi-")
endif()
if(CMAKE_HOST_WIN32)
    set(_ext ".exe")
else()
    set(_ext "")
endif()

set(CMAKE_C_COMPILER   "${_prefix}gcc${_ext}")
set(CMAKE_CXX_COMPILER "${_prefix}g++${_ext}")
set(CMAKE_ASM_COMPILER "${_prefix}gcc${_ext}")
set(CMAKE_OBJCOPY      "${_prefix}objcopy${_ext}" CACHE FILEPATH "")
set(CMAKE_SIZE         "${_prefix}size${_ext}" CACHE FILEPATH "")

# Cross compiler cannot link a test program without a linker script.
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
