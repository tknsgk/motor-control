# Host unit tests for core/, comm/, control/ and estimation/ (built with the native compiler).

add_executable(unit_tests
    main.cpp
    test_analog.cpp
    test_offset_calibrator.cpp
    test_text_format.cpp
    test_transforms.cpp
    test_svpwm.cpp
    test_open_loop.cpp
    test_pi_controller.cpp
    test_current_controller.cpp
    test_estimation.cpp
    test_sensorless_drive.cpp
    test_wave_capture.cpp
    test_comm_link.cpp)
target_include_directories(unit_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_SOURCE_DIR}/core
    ${CMAKE_SOURCE_DIR}/comm
    ${CMAKE_SOURCE_DIR}/control
    ${CMAKE_SOURCE_DIR}/estimation)
if(MSVC)
    target_compile_options(unit_tests PRIVATE /W4)
else()
    target_compile_options(unit_tests PRIVATE -Wall -Wextra -Wpedantic)
endif()

add_test(NAME unit_tests COMMAND unit_tests)
