cmake_minimum_required(VERSION 3.15...3.27)
project(cariboulite_radio_backend LANGUAGES C)

# Standalone CMake build for the radio backend, controller, monitor and their
# tests. Replaces the former Makefile. Executables stay in
# <repo>/build/radio-backend/ and the SDK shared library is expected prebuilt
# in <repo>/build/ (build software/libcariboulite first).

get_filename_component(ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../.." ABSOLUTE)
set(SRC "${ROOT}/software/libcariboulite/src")
set(HERE "${CMAKE_CURRENT_SOURCE_DIR}")
set(LIBDIR "${ROOT}/build" CACHE PATH "Directory containing libcariboulite.so")
set(OUT "${ROOT}/build/radio-backend")

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

add_compile_definitions(_GNU_SOURCE _POSIX_C_SOURCE=200809L)
add_compile_options(-O3 -g -Wall -Wextra -Wno-unused-parameter -Wno-missing-braces)
include_directories(${SRC} ${HERE})

set(DSPFLAGS -ffast-math -fno-math-errno -funroll-loops)

# SDK sources shared with cariboulite_test_app, compiled with DSP flags.
set(BACKEND_SDK_SOURCES
    ${SRC}/radio_profile.c
    ${SRC}/rx_pipeline.c
    ${SRC}/pipeline_transport.c
    ${SRC}/pipeline_runtime.c
    ${SRC}/nbfm_demod.c
    ${SRC}/nbfm_demod_dsp.c
    ${SRC}/demod_worker.c
    ${SRC}/wbfm_demod.c
    ${SRC}/am_demod.c
    ${SRC}/noise_squelch.c
    ${SRC}/carrier_squelch.c
    ${SRC}/alsa_sink.c
    ${SRC}/tx_pipeline.c
    ${SRC}/tx_audio_buffer.c
    ${SRC}/mod_worker.c
    ${SRC}/nbfm_mod.c
    ${SRC}/alsa_source.c
    ${SRC}/tone_source.c
    ${SRC}/cw_keyer.c
    ${SRC}/cw_session.c)
set_source_files_properties(${BACKEND_SDK_SOURCES} PROPERTIES
    COMPILE_OPTIONS "${DSPFLAGS}")

file(MAKE_DIRECTORY ${OUT})

add_executable(cariboulite_radio_backend
    ${BACKEND_SDK_SOURCES}
    ${SRC}/modem_snapshot.c
    main.c
    status_publisher.c
    command_protocol.c
    control_server.c)
target_link_libraries(cariboulite_radio_backend PRIVATE
    ${LIBDIR}/libcariboulite.so asound pthread m)
set_target_properties(cariboulite_radio_backend PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY ${OUT}
    BUILD_RPATH ${LIBDIR})

add_executable(cariboulite_radio_controller
    radio_controller.c
    headset_ptt.c
    command_protocol.c)
target_link_libraries(cariboulite_radio_controller PRIVATE m)
set_target_properties(cariboulite_radio_controller PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY ${OUT})

# Python resolves the source symlink before importing the adjacent register
# decoder, so the monitor stays a symlink into the source tree.
add_custom_command(
    OUTPUT ${OUT}/cariboulite_radio_monitor
    COMMAND ${CMAKE_COMMAND} -E rm -f ${OUT}/cariboulite_radio_monitor
    COMMAND ${CMAKE_COMMAND} -E create_symlink
        ${HERE}/../cariboulite_radio_monitor.py
        ${OUT}/cariboulite_radio_monitor
    DEPENDS ${HERE}/../cariboulite_radio_monitor.py
    COMMENT "Linking cariboulite_radio_monitor")
add_custom_target(cariboulite_radio_monitor ALL
    DEPENDS ${OUT}/cariboulite_radio_monitor)

enable_testing()

function(add_backend_test name)
    add_executable(${name} ${ARGN})
    target_compile_options(${name} PRIVATE -Werror)
    set_target_properties(${name} PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${OUT})
    add_test(NAME ${name} COMMAND ${name})
    set_tests_properties(${name} PROPERTIES WORKING_DIRECTORY ${ROOT})
endfunction()

add_backend_test(test_status_publisher
    status_publisher.c test_status_publisher.c)
add_backend_test(test_modem_snapshot
    ${SRC}/modem_snapshot.c ${SRC}/radio_profile.c test_modem_snapshot.c)
target_link_libraries(test_modem_snapshot PRIVATE pthread m)
add_backend_test(test_command_protocol
    command_protocol.c test_command_protocol.c)
target_link_libraries(test_command_protocol PRIVATE m)
add_backend_test(test_control_server
    control_server.c command_protocol.c status_publisher.c test_control_server.c)
target_link_libraries(test_control_server PRIVATE m)

add_executable(test_sinad ${ROOT}/software/libcariboulite/tests/test_sinad.c)
set_source_files_properties(${ROOT}/software/libcariboulite/tests/test_sinad.c
    PROPERTIES COMPILE_OPTIONS "${DSPFLAGS}")
target_compile_options(test_sinad PRIVATE -Werror)
target_link_libraries(test_sinad PRIVATE m)
set_target_properties(test_sinad PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${OUT})
add_test(NAME test_sinad COMMAND test_sinad)
set_tests_properties(test_sinad PROPERTIES WORKING_DIRECTORY ${ROOT})

find_package(Python3 REQUIRED COMPONENTS Interpreter)

set(PYTHON_TESTS
    test_smi_rx_stream
    test_smi_raw_capture
    test_smi_tx_wire
    test_am_demod
    test_ssb_demod
    test_rx_audio_output
    test_rx_rates
    test_tx_rates
    test_cdcss
    test_cdcss_backend
    test_ctcss
    test_ctcss_sinad
    test_ctcss_backend
    test_tx_dynamics
    test_tx_dynamics_backend
    test_am_mod
    test_ssb_mod
    test_am_dac_shaping
    test_radio_backend
    test_rx_control_backend
    test_radio_control
    test_tx_control_backend
    test_fpga_control_backend
    test_cw
    test_cw_session
    test_cw_playback_stall
    test_cw_backend
    test_headset_ptt
    test_headset_decoder)

foreach(test_name IN LISTS PYTHON_TESTS)
    add_test(NAME ${test_name}
        COMMAND ${Python3_EXECUTABLE}
            ${ROOT}/software/libcariboulite/tests/${test_name}.py)
    set_tests_properties(${test_name} PROPERTIES WORKING_DIRECTORY ${ROOT})
endforeach()
