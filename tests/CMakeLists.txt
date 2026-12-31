cmake_minimum_required(VERSION 3.16)
project(suspended_spheres_host C CXX)

# Host-only harness.  The shared core lives in ../lib/motion_core and is
# compiled here for the PC; rp2040/ is firmware-only and PlatformIO compiles
# the very same core sources.  Invoke as:
#
#     cmake -S tests -B build && cmake --build build
#     ./build/motion_core_tests
#
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(MOTION_CORE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../lib/motion_core")
set(PATTERN_CORE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../lib/pattern_core")
set(TMC_UART_BITS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../lib/tmc_uart_bits")
set(HOMING_CORE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../lib/homing_core")
set(HOMING_TRACE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../lib/homing_trace")
set(HOMING_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../lib/homing")
set(STEPPER_CORE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../lib/stepper_core")
set(RELEASE_CORE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../lib/release_core")
set(FLEET_CORE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../lib/fleet_core")
set(PANEL_CORE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../lib/panel_core")
set(NET_CORE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../lib/net_core")
set(LANG_CORE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../lib/lang_core")
set(SHOW_CORE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../lib/show_core")
set(FLY_BSP_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../lib/fly_bsp")
set(TMC_REGS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../lib/tmc_regs")
set(FLY_PRECAUTION_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../lib/fly_precaution")
set(FLY_LOOP_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../lib/fly_loop")
set(BENCH_CORE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../lib/bench_core")
set(FLY_NODE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../lib/fly_node")
set(CAN_CORE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../lib/can_core")
set(TMC_INIT_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../lib/tmc_init")
set(BSP_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../lib/bsp")
set(BUS_SWEEP_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../lib/bus_sweep")
set(DIAG_LATCH_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../lib/diag_latch")
set(TMC_WIRE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../lib/tmc_wire")
set(STATUS_LED_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../lib/status_led")
set(SPAN_MEASURE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../lib/span_measure")
set(SINE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../lib/sine")
set(PLAYBACK_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../lib/playback")
set(TMC2209_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../lib/tmc2209")

add_library(motion_core STATIC
    "${MOTION_CORE_DIR}/src/motion_core.cpp"
)
target_include_directories(motion_core PUBLIC
    "${MOTION_CORE_DIR}/include"
)

add_library(show_core STATIC
    "${SHOW_CORE_DIR}/src/show_hbp.cpp"
    "${SHOW_CORE_DIR}/src/show_node.cpp"
    "${SHOW_CORE_DIR}/src/show_miss.cpp"
)
target_include_directories(show_core PUBLIC
    "${SHOW_CORE_DIR}/include"
)
target_link_libraries(show_core PUBLIC motion_core)

add_library(pattern_core STATIC
    "${PATTERN_CORE_DIR}/src/bake.cpp"
    "${PATTERN_CORE_DIR}/src/hbp.cpp"
    "${PATTERN_CORE_DIR}/src/json.cpp"
    "${PATTERN_CORE_DIR}/src/limits.cpp"
    "${PATTERN_CORE_DIR}/src/live.cpp"
)
target_include_directories(pattern_core PUBLIC
    "${PATTERN_CORE_DIR}/include"
)
target_link_libraries(pattern_core PUBLIC motion_core)

add_library(tmc_uart_bits STATIC
    "${TMC_UART_BITS_DIR}/src/tmc_uart_bits.cpp"
)
target_include_directories(tmc_uart_bits PUBLIC
    "${TMC_UART_BITS_DIR}/include"
)

add_library(homing_core STATIC
    "${HOMING_CORE_DIR}/src/homing_core.cpp"
)
target_include_directories(homing_core PUBLIC
    "${HOMING_CORE_DIR}/include"
    "${FLY_BSP_DIR}/include"
)

add_library(fly_bsp STATIC
    "${FLY_BSP_DIR}/src/fly_bsp.cpp"
)
target_include_directories(fly_bsp PUBLIC
    "${FLY_BSP_DIR}/include"
)

add_library(homing_trace STATIC
    "${HOMING_TRACE_DIR}/src/homing_trace.cpp"
)
target_include_directories(homing_trace PUBLIC
    "${HOMING_TRACE_DIR}/include"
)

# The homing policy over fly_bsp::Ops (lib/homing). It holds no hardware
# singleton: the caller owns one Controller and passes the ops table in.
add_library(homing STATIC
    "${HOMING_DIR}/src/homing.cpp"
)
target_include_directories(homing PUBLIC
    "${HOMING_DIR}/include"
)
target_link_libraries(homing PUBLIC homing_core homing_trace fly_bsp)

add_library(stepper_core STATIC
    "${STEPPER_CORE_DIR}/src/stepper_core.cpp"
)
target_include_directories(stepper_core PUBLIC
    "${STEPPER_CORE_DIR}/include"
)

add_library(tmc_regs STATIC
    "${TMC_REGS_DIR}/src/tmc_regs.cpp"
)
target_include_directories(tmc_regs PUBLIC
    "${TMC_REGS_DIR}/include"
    "${FLY_BSP_DIR}/include"
)

add_library(bench_core STATIC
    "${BENCH_CORE_DIR}/src/bench_core.cpp"
    "${BENCH_CORE_DIR}/src/bench_ops.cpp"
)
target_include_directories(bench_core PUBLIC
    "${BENCH_CORE_DIR}/include"
)
target_link_libraries(bench_core PUBLIC homing_core homing playback sine
    span_measure fly_bsp)

add_library(fly_precaution STATIC
    "${FLY_PRECAUTION_DIR}/src/fly_precaution.cpp"
)
target_include_directories(fly_precaution PUBLIC
    "${FLY_PRECAUTION_DIR}/include"
    "${FLY_BSP_DIR}/include"
)

add_library(fly_loop STATIC
    "${FLY_LOOP_DIR}/src/fly_loop.cpp"
    "${FLY_LOOP_DIR}/src/fly_iterate.cpp"
)
target_include_directories(fly_loop PUBLIC
    "${FLY_LOOP_DIR}/include"
    "${FLY_BSP_DIR}/include"
)

add_library(fly_node STATIC
    "${FLY_NODE_DIR}/src/fly_node.cpp"
)
target_include_directories(fly_node PUBLIC
    "${FLY_NODE_DIR}/include"
)
target_link_libraries(fly_node PUBLIC motion_core homing_core)
target_link_libraries(fly_loop PUBLIC fly_node fly_precaution homing playback
    span_measure sine status_led tmc2209)

add_library(can_core STATIC
    "${CAN_CORE_DIR}/src/can_core.cpp"
)
target_include_directories(can_core PUBLIC
    "${CAN_CORE_DIR}/include"
)
target_link_libraries(can_core PUBLIC motion_core)

add_library(tmc_init STATIC
    "${TMC_INIT_DIR}/src/tmc_init.cpp"
)
target_include_directories(tmc_init PUBLIC
    "${TMC_INIT_DIR}/include"
    "${FLY_BSP_DIR}/include"
)
target_link_libraries(tmc_init PUBLIC tmc_regs)

add_library(bus_sweep STATIC
    "${BUS_SWEEP_DIR}/src/bus_sweep.cpp"
)
target_include_directories(bus_sweep PUBLIC
    "${BUS_SWEEP_DIR}/include"
    "${BSP_DIR}/include"
)
target_link_libraries(bus_sweep PUBLIC tmc_uart_bits tmc_wire)

add_library(diag_latch STATIC
    "${DIAG_LATCH_DIR}/src/diag_latch.cpp"
)
target_include_directories(diag_latch PUBLIC
    "${DIAG_LATCH_DIR}/include"
    "${BSP_DIR}/include"
)

add_library(tmc_wire STATIC
    "${TMC_WIRE_DIR}/src/tmc_wire.cpp"
)
target_include_directories(tmc_wire PUBLIC
    "${TMC_WIRE_DIR}/include"
    "${BSP_DIR}/include"
    "${DIAG_LATCH_DIR}/include"
)
target_link_libraries(tmc_wire PUBLIC tmc_uart_bits diag_latch)

add_library(status_led STATIC
    "${STATUS_LED_DIR}/src/status_led.cpp"
)
target_include_directories(status_led PUBLIC
    "${STATUS_LED_DIR}/include"
)
target_link_libraries(status_led PUBLIC motion_core)

add_library(span_measure STATIC
    "${SPAN_MEASURE_DIR}/src/span_measure.cpp"
)
target_include_directories(span_measure PUBLIC
    "${SPAN_MEASURE_DIR}/include"
    "${HOMING_CORE_DIR}/include"
    "${FLY_BSP_DIR}/include"
)

add_library(sine STATIC
    "${SINE_DIR}/src/sine.cpp"
)
target_include_directories(sine PUBLIC
    "${SINE_DIR}/include"
)
target_link_libraries(sine PUBLIC m)

add_library(playback STATIC
    "${PLAYBACK_DIR}/src/playback.cpp"
)
target_include_directories(playback PUBLIC
    "${PLAYBACK_DIR}/include"
    "${SHOW_CORE_DIR}/include"
)
target_link_libraries(playback PUBLIC show_core motion_core)

add_library(tmc2209 STATIC
    "${TMC2209_DIR}/src/tmc2209.cpp"
    "${TMC2209_DIR}/src/tmc_log.cpp"
)
target_include_directories(tmc2209 PUBLIC
    "${TMC2209_DIR}/include"
    "${BSP_DIR}/include"
    "${FLY_BSP_DIR}/include"
)
target_link_libraries(tmc2209 PUBLIC tmc_uart_bits tmc_wire tmc_regs tmc_init)

add_library(release_core STATIC
    "${RELEASE_CORE_DIR}/src/release_core.cpp"
)
target_include_directories(release_core PUBLIC
    "${RELEASE_CORE_DIR}/include"
)

add_library(panel_core STATIC
    "${PANEL_CORE_DIR}/src/panel_core.cpp"
)
target_link_libraries(panel_core PUBLIC release_core)
target_include_directories(panel_core PUBLIC
    "${PANEL_CORE_DIR}/include"
)

add_library(net_core STATIC
    "${NET_CORE_DIR}/src/net_core.cpp"
)
target_link_libraries(net_core PUBLIC release_core panel_core)
target_include_directories(net_core PUBLIC
    "${NET_CORE_DIR}/include"
)

add_library(lang_core STATIC
    "${LANG_CORE_DIR}/src/lang_core.cpp"
)
target_include_directories(lang_core PUBLIC
    "${LANG_CORE_DIR}/include"
)

add_library(fleet_core STATIC
    "${FLEET_CORE_DIR}/src/fleet_core.cpp"
)
target_link_libraries(fleet_core PUBLIC release_core motion_core)
target_include_directories(fleet_core PUBLIC
    "${FLEET_CORE_DIR}/include"
)

# One host executable.  test_runner.cpp is C++17; abi_c.c is the C caller
# that proves H4 (unmangled names, matching integer widths).
add_executable(motion_core_tests
    test_list.cpp
    test_runner.cpp
    test_identifiers.cpp
    test_payloads.cpp
    test_protocol.cpp
    test_bus.cpp
    test_playback.cpp
    test_steps.cpp
    test_node.cpp
    test_show.cpp
    test_transition.cpp
    test_system.cpp
    test_commission.cpp
    test_pattern.cpp
    test_live.cpp
    test_tmc_uart_bits.cpp
    test_tmc_regs.cpp
    test_sg_ring.cpp
    test_fly_precaution.cpp
    test_fly_loop.cpp
    test_fly_iterate.cpp
    test_show_endstop.cpp
    test_virtual_can.cpp
    test_show_player.cpp
    test_panel_console.cpp
    test_playlist.cpp
    "${CMAKE_CURRENT_SOURCE_DIR}/../esp32gui/src/playlist.cpp"
    test_fly_loop_frame.cpp
    test_fly_node.cpp
    test_can_core.cpp
    test_homing_ring.cpp
    test_stepper_core.cpp
    test_bsp_contract.cpp
    test_diag_latch.cpp
    test_motion_edges.cpp
    test_motion_limits.cpp
    test_uart_sim.cpp
    test_tmc_init.cpp
    test_tmc_wire.cpp
    test_tmc2209.cpp
    test_bus_sweep.cpp
    test_status_led.cpp
    status_led_bsp_pc.cpp
    test_span_measure.cpp
    span_measure_bsp_pc.cpp
    test_endstop_place.cpp
    test_span_home_x2.cpp
    span_world.cpp
    test_sine.cpp
    sine_bsp_pc.cpp
    test_playback_module.cpp
    playback_bsp_pc.cpp
    test_bench_core.cpp
    fly_bsp_stub.cpp
    uart_sim.cpp
    bsp_pc.cpp
    test_homing_core.cpp
    test_homing_overrun.cpp
    test_homing_phase.cpp
    test_homing_calibrate.cpp
    test_homing_replay.cpp
    test_homing_restore.cpp
    test_homing_repeatability.cpp
    test_homing_controller.cpp
    test_release_r0.cpp
    test_release_core.cpp
    test_release_pack.cpp
    test_fleet_core.cpp
    test_panel_core.cpp
    test_ota_core.cpp
    test_workflow.cpp
    test_net_core.cpp
    test_lang.cpp
    # The todo/40-41 stroke tier runs last: FS/PS are hermetic, but ES4
    # brings the production tmc2209 up on the UART simulator, and TM0's
    # cold-start check must run before any begin(). Registration order is
    # link order, so this placement is load-bearing.
    test_fly_stroke.cpp
    test_panel_stroke.cpp
    test_e2e_stroke.cpp
    fleet_sim_engine.cpp
    test_pose_fleet.cpp
    abi_c.c
)

target_link_libraries(motion_core_tests PRIVATE motion_core show_core pattern_core
    tmc_uart_bits homing_core homing release_core fleet_core panel_core net_core lang_core
    tmc_regs fly_precaution fly_loop fly_node can_core homing_trace stepper_core tmc_init tmc_wire tmc2209 status_led span_measure sine playback bench_core diag_latch bus_sweep)
target_include_directories(motion_core_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../esp32gui/include
)

# Release packer: writes a release directory, never publishes.
add_executable(release_pack
    "${CMAKE_CURRENT_SOURCE_DIR}/../tools/release_pack.cpp"
)
target_link_libraries(release_pack PRIVATE release_core)

# Headless authoring tool: bake one file, write its report, optionally export.
add_executable(pattern_check
    "${CMAKE_CURRENT_SOURCE_DIR}/../tools/pattern_check.cpp"
)
target_link_libraries(pattern_check PRIVATE pattern_core)

# Host fleet simulation / JSON-lines publisher for the webapp's simulated
# installation mode (todo 43 amendment).
add_executable(fleet_sim
    "${CMAKE_CURRENT_SOURCE_DIR}/../tools/fleet_sim.cpp"
    fleet_sim_engine.cpp
    fly_bsp_stub.cpp
    playback_bsp_pc.cpp
    sine_bsp_pc.cpp
    span_measure_bsp_pc.cpp
    span_world.cpp
    bsp_pc.cpp
    status_led_bsp_pc.cpp
    uart_sim.cpp
)
target_include_directories(fleet_sim PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../esp32gui/include
)
target_link_libraries(fleet_sim PRIVATE motion_core show_core pattern_core
    tmc_uart_bits homing_core homing release_core fleet_core panel_core net_core lang_core
    tmc_regs fly_precaution fly_loop fly_node can_core homing_trace stepper_core tmc_init tmc_wire tmc2209 status_led span_measure sine playback bench_core diag_latch bus_sweep)

# H3: forbid float and double in the core directory.  The scan covers the
# public headers and the sources; comments are stripped first.
set(CORE_FILES "${MOTION_CORE_DIR}/include/motion_core.h")
file(GLOB CORE_SOURCES "${MOTION_CORE_DIR}/src/*.cpp")
list(APPEND CORE_FILES ${CORE_SOURCES})

foreach(_src ${CORE_FILES})
    file(READ "${_src}" _content)
    string(REGEX REPLACE "//[^\n]*" "" _content "${_content}")
    string(REGEX REPLACE "/\\*([^*]|\\*+[^*/])*\\*+/" "" _content "${_content}")
    if(_content MATCHES "(^|[^A-Za-z0-9_])float([^A-Za-z0-9_]|$)"
       OR _content MATCHES "(^|[^A-Za-z0-9_])double([^A-Za-z0-9_]|$)")
        message(FATAL_ERROR
            "H3 violation: floating-point type found in core file ${_src}. "
            "Conversion to floating point is allowed only in the renderer "
            "and in test printers.")
    endif()
endforeach()

# The runtime H3 test only passes if this configure-time scan ran.
target_compile_definitions(motion_core_tests PRIVATE MC_H3_CHECK_RAN=1)
target_compile_definitions(motion_core_tests PRIVATE
    RELEASE_PACK_BIN="$<TARGET_FILE:release_pack>"
    SHOW_GOLDEN_HBP="${CMAKE_CURRENT_SOURCE_DIR}/fixtures/golden_sine.hbp"
    ESP32GUI_PLATFORMIO_INI="${CMAKE_CURRENT_SOURCE_DIR}/../esp32gui/platformio.ini"
    ESP32GUI_RELEASE_GATE_H="${CMAKE_CURRENT_SOURCE_DIR}/../esp32gui/include/release_gate.h"
    RELEASE_WORKFLOW_YML="${CMAKE_CURRENT_SOURCE_DIR}/../.github/workflows/release.yml"
    SHOW_PLAYER_CPP="${CMAKE_CURRENT_SOURCE_DIR}/../esp32gui/src/show_player.cpp"
    ESP32GUI_COMMISSION_CPP="${CMAKE_CURRENT_SOURCE_DIR}/../esp32gui/src/commission.cpp")

# The 60 s take is a 1.9 MB generated file and sd/ is not in the repository.
# Run the extra parse check only where the SD export exists locally.
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../sd/animations/sine_60s.hbp")
    target_compile_definitions(motion_core_tests PRIVATE
        SHOW_SINE60_HBP="${CMAKE_CURRENT_SOURCE_DIR}/../sd/animations/sine_60s.hbp")
endif()

add_dependencies(motion_core_tests release_pack)
