cmake_minimum_required(VERSION 3.20)

project(motor_control LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_FLAGS_RELEASE "-O2 -g -DNDEBUG")
set(CMAKE_CXX_FLAGS_DEBUG "-Og -g3")

# Two build modes:
#   - with cmake/arm-none-eabi.cmake as toolchain file: firmware for the board
#   - without it (native compiler): unit tests of the hardware-independent code
if(NOT CMAKE_CROSSCOMPILING)
    enable_testing()
    add_subdirectory(tests)
    return()
endif()

set(BOARD_DIR ${CMAKE_SOURCE_DIR}/boards/b-g431b-esc1)

# ---- Target-wide compile/link options ---------------------------------------
set(MCU_FLAGS -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard)

add_library(mcu_options INTERFACE)
target_compile_definitions(mcu_options INTERFACE STM32G431xx)
target_include_directories(mcu_options INTERFACE
    ${CMAKE_SOURCE_DIR}/third_party/cmsis/core
    ${CMAKE_SOURCE_DIR}/third_party/cmsis/device)
target_compile_options(mcu_options INTERFACE
    ${MCU_FLAGS}
    -ffunction-sections -fdata-sections
    -Wall -Wextra
    $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions -fno-rtti -fno-threadsafe-statics -fno-use-cxa-atexit -Wno-volatile>)
target_link_options(mcu_options INTERFACE
    ${MCU_FLAGS}
    -nostartfiles --specs=nano.specs --specs=nosys.specs
    -Wl,--gc-sections -Wl,--print-memory-usage
    -T${BOARD_DIR}/linker.ld)

# ---- Board support (B-G431B-ESC1) --------------------------------------------
add_library(board_esc1 STATIC
    ${BOARD_DIR}/startup.cpp
    ${BOARD_DIR}/system.cpp
    ${BOARD_DIR}/pwm.cpp
    ${BOARD_DIR}/current_sense.cpp
    ${BOARD_DIR}/uart.cpp)
target_include_directories(board_esc1 PUBLIC ${BOARD_DIR} PRIVATE ${CMAKE_SOURCE_DIR}/comm)
target_link_libraries(board_esc1 PUBLIC mcu_options)

# ---- Hardware-independent code -------------------------------------------------
add_library(mc_core INTERFACE)
target_include_directories(mc_core INTERFACE
    ${CMAKE_SOURCE_DIR}/core
    ${CMAKE_SOURCE_DIR}/comm
    ${CMAKE_SOURCE_DIR}/control
    ${CMAKE_SOURCE_DIR}/estimation
    ${CMAKE_SOURCE_DIR}/motors)

# ---- Firmware images -------------------------------------------------------------
function(add_firmware name)
    add_executable(${name} ${ARGN})
    target_link_libraries(${name} PRIVATE board_esc1 mc_core)
    set_target_properties(${name} PROPERTIES SUFFIX ".elf")
    target_link_options(${name} PRIVATE -Wl,-Map=$<TARGET_FILE_DIR:${name}>/${name}.map)
    add_custom_command(TARGET ${name} POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${name}> $<TARGET_FILE_DIR:${name}>/${name}.bin
        COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${name}> $<TARGET_FILE_DIR:${name}>/${name}.hex
        COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${name}>
        VERBATIM)
endfunction()

add_firmware(bringup_current_sense app/bringup_current_sense.cpp)
add_firmware(bringup_open_loop app/bringup_open_loop.cpp)
add_firmware(bringup_current_loop app/bringup_current_loop.cpp)
add_firmware(bringup_sensorless app/bringup_sensorless.cpp)
add_firmware(sensorless_speed app/sensorless_speed.cpp)
