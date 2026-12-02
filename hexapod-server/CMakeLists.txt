cmake_minimum_required(VERSION 3.16)
include(FetchContent)

project(hexapod-server LANGUAGES CXX)
add_executable(capture_sonar_telemetry tools/capture_sonar_telemetry.cpp)
target_compile_options(capture_sonar_telemetry PRIVATE -Wall -Wextra -Werror)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(HEXAPOD_SERVER_BUILD_TESTS "Build hexapod-server unit tests" OFF)

# Disable third-party tests when fetching dependencies.
set(BUILD_TESTING OFF CACHE BOOL "Disable CTest-based tests" FORCE)
set(BUILD_TESTS OFF CACHE BOOL "Disable project-specific tests" FORCE)

find_package(CppLinuxSerial CONFIG QUIET)

if(TARGET CppLinuxSerial AND NOT TARGET CppLinuxSerial::CppLinuxSerial)
    add_library(CppLinuxSerial::CppLinuxSerial ALIAS CppLinuxSerial)
endif()

if(NOT TARGET CppLinuxSerial::CppLinuxSerial)
    find_path(CPPLINUXSERIAL_INCLUDE_DIR
        NAMES CppLinuxSerial/SerialPort.hpp
    )
    find_library(CPPLINUXSERIAL_LIBRARY
        NAMES CppLinuxSerial cpplinuxserial
    )

    include(FindPackageHandleStandardArgs)
    find_package_handle_standard_args(CppLinuxSerial
        REQUIRED_VARS CPPLINUXSERIAL_INCLUDE_DIR CPPLINUXSERIAL_LIBRARY
    )

    if(NOT CppLinuxSerial_FOUND)
        message(FATAL_ERROR "CppLinuxSerial not found. Install it system-wide (for example via the setup script) or provide CppLinuxSerial_DIR.")
    endif()

    add_library(CppLinuxSerial::CppLinuxSerial UNKNOWN IMPORTED)
    set_target_properties(CppLinuxSerial::CppLinuxSerial PROPERTIES
        IMPORTED_LOCATION "${CPPLINUXSERIAL_LIBRARY}"
        INTERFACE_INCLUDE_DIRECTORIES "${CPPLINUXSERIAL_INCLUDE_DIR}"
    )
endif()

find_package(toml11 REQUIRED)
find_package(OpenSSL REQUIRED COMPONENTS SSL Crypto)

# Some CppLinuxSerial packages export a non-existent "/CppLinuxSerial" include
# directory in INTERFACE_INCLUDE_DIRECTORIES, which causes configuration to fail
# before build begins. Strip any include entries that do not exist so the imported
# target remains usable across environments.
get_target_property(CPPLINUXSERIAL_INTERFACE_INCLUDES CppLinuxSerial::CppLinuxSerial INTERFACE_INCLUDE_DIRECTORIES)
if(CPPLINUXSERIAL_INTERFACE_INCLUDES)
    set(CPPLINUXSERIAL_VALID_INCLUDES "")
    foreach(CPPLINUXSERIAL_INCLUDE_DIR IN LISTS CPPLINUXSERIAL_INTERFACE_INCLUDES)
        if(EXISTS "${CPPLINUXSERIAL_INCLUDE_DIR}")
            list(APPEND CPPLINUXSERIAL_VALID_INCLUDES "${CPPLINUXSERIAL_INCLUDE_DIR}")
        endif()
    endforeach()

    if(CPPLINUXSERIAL_VALID_INCLUDES)
        set_property(TARGET CppLinuxSerial::CppLinuxSerial PROPERTY INTERFACE_INCLUDE_DIRECTORIES "${CPPLINUXSERIAL_VALID_INCLUDES}")
    endif()
endif()

set(HEXAPOD_SERVER_MAIN_SOURCE "${CMAKE_CURRENT_SOURCE_DIR}/src/app/hexapod-server.cpp")

# Keep this list explicit so target composition is deterministic and reviewable.
# When adding a new src/*.cpp file, append it to the subsystem block below and
# keep the entry sorted within that block.
set(HEXAPOD_SERVER_SOURCES
    # app
    "${CMAKE_CURRENT_SOURCE_DIR}/src/app/runtime_teardown.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/app/shutdown_summary.cpp"

    # config
    "${CMAKE_CURRENT_SOURCE_DIR}/src/config/calibrations_section_parser.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/config/config_validation.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/config/geometry_config.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/config/geometry_section_parser.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/config/motor_calibration_validator.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/config/runtime_section_parser.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/config/toml_parser.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/config/transport_section_parser.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/config/tuning_section_parser.cpp"

    # control
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/body_controller.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/body_pose_controller.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/calibration_probe.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/cli_options.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/command_governor.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/command_channel.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/contact_foot_response.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/control_config.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/control_pipeline.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/estimator.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/freshness_policy.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/foot_planners.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/foot_terrain.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/foothold_planner.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/foot_reachability.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/gait_params.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/gait_scheduler.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/geometry_profile_service.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/interactive_calibration_actions.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/interactive_input_mapper.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/joint_angle_gravity_feedforward.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/local_map.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/local_planner.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/loop_executor.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/loop_timing.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/locomotion_command.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/locomotion_feasibility.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/locomotion_stability.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/rate_feasible_swing.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/support_exchange_preview.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/measured_handoff_coordinator.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/body_foothold_planner.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/nav_executable_motion.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/nav_terrain_observation.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/nav_terrain_foothold_admission.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/nav_gait_obstacle_recovery.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/nav_executable_live_adapter.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/hardware_software_prep.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/disturbance_matrix.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/nav_terrain_live_adapter.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/nav_obstacle_live_adapter.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/tripod_support_exchange.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/mode_runners.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/motion_intent_utils.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/native_set_control_aid.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/probabilistic_observer.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/physics_interval_source.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/probabilistic_control_aid.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/native_completed_control_aid.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/probabilistic_replay_source.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/navigation_manager.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/nav_primitives.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/nav_to_locomotion.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/nav_locomotion_bridge.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/physics_sim_estimator.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/matrix_lidar_local_map_source.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/physics_sim_local_map_source.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/plane_estimation.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/probe_contact_logic.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/replay_json.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/replay_logger.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/robot_control.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/robot_runtime.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/runtime_diagnostics_reporter.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/runtime_freshness_gate.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/runtime_timing_metrics.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/safety_supervisor.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/servo_observer.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/state_fusion.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/servo_dynamics_fit.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/status_reporter.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/support_assessment.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/swing_trajectory.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/telemetry_json.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/telemetry_publisher.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/touch_residuals.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/control/visualiser_telemetry.cpp"

    # hardware
    "${CMAKE_CURRENT_SOURCE_DIR}/src/hardware/async_drive_bridge.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/hardware/async_observe_only_bridge.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/hardware/async_state_observer.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/hardware/bridge_command_api.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/hardware/bridge_link_manager.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/hardware/command_client.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/hardware/handshake_client.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/hardware/hardware_bridge.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/hardware/hardware_state_codec.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/hardware/joint_feedback_estimator.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/hardware/physics_sim_bridge.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/hardware/serialCommsServer.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/hardware/tcp_packet_endpoint.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/hardware/sim_hardware_bridge.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/hardware/transport_session.cpp"

    # input
    "${CMAKE_CURRENT_SOURCE_DIR}/src/input/evdev_gamepad_controller.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/input/virtual_gamepad_controller.cpp"

    # kinematics
    "${CMAKE_CURRENT_SOURCE_DIR}/src/kinematics/leg_fk.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/kinematics/leg_ik.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/kinematics/types.cpp"

    # scenario
    "${CMAKE_CURRENT_SOURCE_DIR}/src/scenario/scenario_driver.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/scenario/scenario_session.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/sensors/imu_physics.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/sensors/matrix_lidar_physics.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/sensors/software_imu.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/sensors/sonar_observer.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/sensors/optical_flow_observer.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/sensors/flow_velocity_aid.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/sensors/body_imu_observer.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/sensors/body_imu_shadow.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/sensors/sonar_height_aid.cpp"

    # utils
    "${CMAKE_CURRENT_SOURCE_DIR}/src/utils/logger.cpp"
)

add_library(hexapod_server_core
    ${HEXAPOD_SERVER_SOURCES}
    ../hexapod-common/async_link_protocol.cpp
    ../hexapod-common/async_state_mailbox.cpp
    ../hexapod-common/framing.cpp
)
# Component evidence is reusable only for the unchanged estimator/projection and
# immutable result records. A mismatch disables the simulation consumer, not the
# default/observation build. CMake rechecks pins whenever these files change.
set(PROBABILISTIC_COMPONENTS_PINNED 1)
function(probabilistic_component_pin relative expected)
    set(path "${CMAKE_CURRENT_SOURCE_DIR}/${relative}")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${path}")
    if(EXISTS "${path}")
        file(SHA256 "${path}" actual)
    else()
        set(actual missing)
    endif()
    if(NOT actual STREQUAL expected)
        set(PROBABILISTIC_COMPONENTS_PINNED 0 PARENT_SCOPE)
        message(WARNING "Statistical simulation consumer disabled: changed component ${relative}")
    endif()
endfunction()
probabilistic_component_pin(tools/support/practical_probabilistic_filter.hpp b831fc515a06a3c12860c595e68210f7bd810abeb372067f8c681127766d637c)
probabilistic_component_pin(tools/support/practical_probabilistic_tilt.hpp 471950ef2dbc3eafe85020bebdb25d04d106edc05b650f3660ff0cfb103cefae)
probabilistic_component_pin(tools/support/practical_probabilistic_worker.hpp 0edebedb07d8fd230a24f0189f502ab5bac8a2feb6b722afb2ff10f13d0b600a)
probabilistic_component_pin(tools/support/practical_probabilistic_session.hpp 9e428854e0e0d18f15e44c186b945b5a3f6bb30e3d3ad7db4870be168face934)
probabilistic_component_pin(tools/support/practical_probabilistic_publication.hpp ced48c7b1cd440f7b201c0580bbec46c529f04157fd11f83482b4367ea38b816)
probabilistic_component_pin(tools/replay_practical_probabilistic_filter.cpp 1318030eb6cfc440f4d8602ac624e85fa06f1ce40ccfa246ab78c1e1ab36b0b7)
probabilistic_component_pin(../docs/testing-baselines/hardware/practical-probabilistic-hv-v3-200-result-2026-11-03.json 4a20f4a4de32a34e2372fb16a9313a13563c8f64c201c3cbdc78c88e26b85c08)
probabilistic_component_pin(../docs/testing-baselines/hardware/practical-probabilistic-tilt-only-v5-result-2026-11-04.json ecc132447677b3b99a22a33601527ba9d67e8dee40cf594f2907fe39a6444f2d)
target_compile_definitions(hexapod_server_core PRIVATE PROBABILISTIC_COMPONENTS_PINNED=${PROBABILISTIC_COMPONENTS_PINNED})
# Separate engineering consumer: immutable interval math/contract pins do not
# turn its asynchronous integration into the archived fixed-lag qualification.
probabilistic_component_pin(tools/support/practical_interval_imu.hpp 601a0943f3d7f29f80f8edb4fb36a1cfc49dfb9d34b896aa16381f359faf6d63)
probabilistic_component_pin(../docs/testing-baselines/gates/practical-native-coherent-gait-demand-v1.json 58f7cdf060747c1da230511ba123f3382e7d4f48c0867f451eb8fe689bba1a8e)
target_compile_definitions(hexapod_server_core PRIVATE NATIVE_COMPLETED_COMPONENTS_PINNED=${PROBABILISTIC_COMPONENTS_PINNED})
add_executable(probe_sonar_link tools/probe_sonar_link.cpp)
target_link_libraries(probe_sonar_link PRIVATE hexapod_server_core)
add_executable(probe_async_link_rail_off tools/probe_async_link_rail_off.cpp)
target_link_libraries(probe_async_link_rail_off PRIVATE hexapod_server_core)
target_compile_options(probe_async_link_rail_off PRIVATE -Wall -Wextra -Werror)
# Batch B1 observation-only reach map emitter (no production controller change).
add_executable(emit_reach_map tools/emit_reach_map.cpp)
target_link_libraries(emit_reach_map PRIVATE hexapod_server_core)
target_compile_options(emit_reach_map PRIVATE -Wall -Wextra -Werror)

target_include_directories(hexapod_server_core
    PUBLIC
        include
        include/app
        include/config
        include/control
        include/hardware
        include/input
        include/kinematics
        include/scenario
        include/sensors
        include/utils
        ../hexapod-common/include
)

if(MSVC)
    target_compile_options(hexapod_server_core PRIVATE /W4 /WX)
else()
    target_compile_options(hexapod_server_core PRIVATE -pedantic-errors -Wall -Wextra -Werror -pthread)
endif()

target_link_libraries(hexapod_server_core
    PUBLIC
        CppLinuxSerial::CppLinuxSerial
        OpenSSL::SSL
        toml11::toml11
)

add_executable(hexapod-server
    ${HEXAPOD_SERVER_MAIN_SOURCE}
)

# Versioned observation-only producer; no application/runtime auto-selection.
# This library builds without test fixtures or calibration/truth generators.
find_package(Threads REQUIRED)
add_library(hexapod_practical_observation_v1 src/observation/practical_v1.cpp)
target_link_libraries(hexapod_practical_observation_v1 PUBLIC hexapod_server_core Threads::Threads)

target_link_libraries(hexapod-server
    PRIVATE
        hexapod_server_core
)

add_executable(hexapod-async-state-observer
    "${CMAKE_CURRENT_SOURCE_DIR}/src/app/hexapod-async-state-observer.cpp")
target_link_libraries(hexapod-async-state-observer PRIVATE hexapod_server_core)

add_executable(hexapod-tripod-support-baseline
    "${CMAKE_CURRENT_SOURCE_DIR}/src/app/hexapod-tripod-support-baseline.cpp"
)

target_link_libraries(hexapod-tripod-support-baseline
    PRIVATE
        hexapod_server_core
)

include(FetchContent)
FetchContent_Declare(nlohmann_json
    GIT_REPOSITORY https://github.com/nlohmann/json.git
    GIT_TAG v3.11.3
    GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(nlohmann_json)
target_link_libraries(hexapod_server_core PRIVATE nlohmann_json::nlohmann_json)

if(HEXAPOD_SERVER_BUILD_TESTS)
    enable_testing()

    set(_HEXAPOD_GATES_DEFAULT_JSON "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/default-v1.json")
    file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/generated")
    file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/generated/test_limits_manifest_paths.hpp"
        "#pragma once\n#define HEXAPOD_DEFAULT_LIMITS_MANIFEST R\"(${_HEXAPOD_GATES_DEFAULT_JSON})\"\n")

    add_library(hexapod_test_support STATIC tests/test_limits_manifest.cpp)
    target_link_libraries(hexapod_test_support PUBLIC nlohmann_json::nlohmann_json)
    target_include_directories(hexapod_test_support PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/tests
        ${CMAKE_CURRENT_BINARY_DIR}/generated
    )

    add_executable(test_robot_runtime_loop tests/test_robot_runtime_loop.cpp)
    target_link_libraries(test_robot_runtime_loop PRIVATE hexapod_server_core)
    add_test(NAME robot_runtime_loop_behavior COMMAND test_robot_runtime_loop)

    add_executable(test_safety_supervisor_faults tests/test_safety_supervisor_faults.cpp)
    target_link_libraries(test_safety_supervisor_faults PRIVATE hexapod_server_core)
    add_test(NAME safety_supervisor_transitions COMMAND test_safety_supervisor_faults)

    add_executable(test_contact_foot_response tests/test_contact_foot_response.cpp)
    target_link_libraries(test_contact_foot_response PRIVATE hexapod_server_core)
    add_test(NAME contact_foot_response COMMAND test_contact_foot_response)

    add_executable(test_state_fusion tests/test_state_fusion.cpp)
    target_link_libraries(test_state_fusion PRIVATE hexapod_server_core)
    add_test(NAME state_fusion COMMAND test_state_fusion)

    add_executable(test_imu_physics tests/test_imu_physics.cpp)
    target_link_libraries(test_imu_physics PRIVATE hexapod_server_core)
    add_test(NAME imu_physics COMMAND test_imu_physics)
    find_package(Python3 COMPONENTS Interpreter QUIET)
    find_program(HEXAPOD_IMU_OPENSSL_EXECUTABLE openssl)
    if(Python3_Interpreter_FOUND AND HEXAPOD_IMU_OPENSSL_EXECUTABLE AND CMAKE_SYSTEM_NAME STREQUAL "Linux")
        add_executable(test_async_drive_bridge tests/test_async_drive_bridge.cpp)
        target_link_libraries(test_async_drive_bridge PRIVATE hexapod_server_core)
        add_test(NAME async_rail_off_probe_policy COMMAND probe_async_link_rail_off --self-test)
        add_test(NAME async_drive_bridge
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_async_drive_bridge.py
                $<TARGET_FILE:test_async_drive_bridge> ${HEXAPOD_IMU_OPENSSL_EXECUTABLE})
        set_tests_properties(async_drive_bridge PROPERTIES TIMEOUT 30)
        add_test(NAME async_drive_bridge_faults
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_async_drive_bridge_faults.py
                $<TARGET_FILE:test_async_drive_bridge> ${HEXAPOD_IMU_OPENSSL_EXECUTABLE})
        set_tests_properties(async_drive_bridge_faults PROPERTIES TIMEOUT 30)
        add_test(NAME async_state_observer
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_async_state_observer.py
                $<TARGET_FILE:hexapod-async-state-observer> ${HEXAPOD_IMU_OPENSSL_EXECUTABLE})
        set_tests_properties(async_state_observer PROPERTIES TIMEOUT 30)
        add_test(NAME imu_shadow
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_imu_shadow.py)
        set_tests_properties(imu_shadow PROPERTIES TIMEOUT 30)
    endif()
    if(Python3_Interpreter_FOUND AND CMAKE_SYSTEM_NAME STREQUAL "Linux")
        add_test(NAME imu_timing
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_imu_timing.py)
        set_tests_properties(imu_timing PROPERTIES TIMEOUT 30)
        add_test(NAME imu_motion_shadow
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_imu_motion_shadow.py)
        set_tests_properties(imu_motion_shadow PROPERTIES TIMEOUT 30)
        add_test(NAME imu_noise_shadow
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_imu_noise_shadow.py)
        set_tests_properties(imu_noise_shadow PROPERTIES TIMEOUT 30)
        add_test(NAME imu_velocity_shadow
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_imu_velocity_shadow.py)
        set_tests_properties(imu_velocity_shadow PROPERTIES TIMEOUT 90)
        add_test(NAME imu_velocity_replay
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_imu_velocity_replay.py)
        set_tests_properties(imu_velocity_replay PROPERTIES TIMEOUT 30)
        add_executable(physics_sim_imu_state_capture tests/physics_sim_imu_state_capture.cpp)
        target_include_directories(physics_sim_imu_state_capture PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-common/include)
        add_test(NAME imu_physics_velocity_shadow
            COMMAND ${Python3_EXECUTABLE}
                ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_imu_physics_velocity_shadow.py
                $<TARGET_FILE:physics_sim_imu_state_capture>)
        set_tests_properties(imu_physics_velocity_shadow PROPERTIES TIMEOUT 90)
    endif()

    add_executable(test_joint_angle_gravity_feedforward tests/test_joint_angle_gravity_feedforward.cpp)
    target_link_libraries(test_joint_angle_gravity_feedforward PRIVATE hexapod_server_core)
    add_test(NAME joint_angle_gravity_feedforward COMMAND test_joint_angle_gravity_feedforward)

    add_executable(test_matrix_lidar tests/test_matrix_lidar.cpp)
    target_link_libraries(test_matrix_lidar PRIVATE hexapod_server_core)
    add_test(NAME matrix_lidar COMMAND test_matrix_lidar)

    add_executable(test_control_pipeline_sanity tests/test_control_pipeline_sanity.cpp)
    target_link_libraries(test_control_pipeline_sanity PRIVATE hexapod_server_core)
    add_test(NAME control_pipeline_output_sanity COMMAND test_control_pipeline_sanity)

    add_executable(test_command_governor tests/test_command_governor.cpp)
    target_link_libraries(test_command_governor PRIVATE hexapod_server_core)
    add_test(NAME command_governor_behavior COMMAND test_command_governor)

    add_executable(test_hardware_bridge_transport
        tests/test_hardware_bridge_transport_main.cpp
        tests/test_hardware_bridge_transport_handshake.cpp
        tests/test_hardware_bridge_transport_failures.cpp
        tests/test_hardware_bridge_transport_commands_power.cpp
        tests/test_hardware_bridge_transport_commands_sensor.cpp
        tests/test_hardware_bridge_transport_commands_servo.cpp
        tests/test_hardware_bridge_transport_commands_led.cpp
        tests/test_hardware_bridge_transport_commands_calibration.cpp
        tests/test_hardware_bridge_transport_capabilities.cpp
    )
    target_link_libraries(test_hardware_bridge_transport PRIVATE hexapod_server_core)
    add_test(NAME hardware_bridge_transport_behavior COMMAND test_hardware_bridge_transport)

    add_executable(test_tcp_packet_endpoint tests/test_tcp_packet_endpoint.cpp)
    target_link_libraries(test_tcp_packet_endpoint PRIVATE hexapod_server_core)
    add_test(NAME tcp_packet_endpoint_loopback COMMAND test_tcp_packet_endpoint)
    find_package(Python3 COMPONENTS Interpreter QUIET)
    find_program(HEXAPOD_OPENSSL_EXECUTABLE openssl)
    if(Python3_Interpreter_FOUND AND HEXAPOD_OPENSSL_EXECUTABLE)
        add_executable(test_tls_packet_endpoint tests/test_tls_packet_endpoint.cpp)
        target_link_libraries(test_tls_packet_endpoint PRIVATE hexapod_server_core)
        add_test(NAME tls_packet_endpoint_mutual_auth
            COMMAND ${Python3_EXECUTABLE}
                ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_tls_packet_endpoint.py
                $<TARGET_FILE:test_tls_packet_endpoint>)
        set_tests_properties(tls_packet_endpoint_mutual_auth PROPERTIES TIMEOUT 20)
    endif()

    add_executable(test_servo_calibration_unified_conversion tests/test_servo_calibration_unified_conversion.cpp)
    target_link_libraries(test_servo_calibration_unified_conversion PRIVATE hexapod_server_core)
    add_test(NAME servo_calibration_unified_conversion COMMAND test_servo_calibration_unified_conversion)

    add_executable(test_motion_intent_through_ik_fk tests/test_motion_intent_through_ik_fk.cpp)
    add_executable(test_swing_link_rate_governor tests/test_swing_link_rate_governor.cpp)
    add_executable(test_in_place_turn_hold tests/test_in_place_turn_hold.cpp)
    target_link_libraries(test_in_place_turn_hold PRIVATE hexapod_server_core)
    add_test(NAME in_place_turn_hold COMMAND test_in_place_turn_hold)
    add_executable(test_locomotion_prefault_metrics tests/test_locomotion_prefault_metrics.cpp)
    target_link_libraries(test_locomotion_prefault_metrics PRIVATE hexapod_server_core)
    add_test(NAME locomotion_prefault_metrics COMMAND test_locomotion_prefault_metrics)
    target_link_libraries(test_swing_link_rate_governor PRIVATE hexapod_server_core)
    add_test(NAME swing_link_rate_governor COMMAND test_swing_link_rate_governor)
    target_link_libraries(test_motion_intent_through_ik_fk PRIVATE hexapod_server_core)
    add_test(NAME motion_intent_through_ik_fk_chain COMMAND test_motion_intent_through_ik_fk)

    add_executable(test_twist_field tests/test_twist_field.cpp)
    target_link_libraries(test_twist_field PRIVATE hexapod_server_core)
    add_test(NAME twist_field COMMAND test_twist_field)

    add_executable(test_locomotion_command tests/test_locomotion_command.cpp)
    target_link_libraries(test_locomotion_command PRIVATE hexapod_server_core)
    add_test(NAME locomotion_command COMMAND test_locomotion_command)

    add_executable(test_locomotion_feasibility tests/test_locomotion_feasibility.cpp)
    target_link_libraries(test_locomotion_feasibility PRIVATE hexapod_server_core)
    add_test(NAME locomotion_feasibility COMMAND test_locomotion_feasibility)

    add_executable(test_foothold_planner tests/test_foothold_planner.cpp)
    target_link_libraries(test_foothold_planner PRIVATE hexapod_server_core)
    add_test(NAME foothold_planner COMMAND test_foothold_planner)

    add_executable(test_foot_reachability tests/test_foot_reachability.cpp)
    target_link_libraries(test_foot_reachability PRIVATE hexapod_server_core)
    add_test(NAME foot_reachability COMMAND test_foot_reachability)

    add_executable(test_swing_contact_height tests/test_swing_contact_height.cpp)
    target_link_libraries(test_swing_contact_height PRIVATE hexapod_server_core)
    add_test(NAME swing_contact_height COMMAND test_swing_contact_height)

    add_executable(test_foot_terrain tests/test_foot_terrain.cpp)
    target_link_libraries(test_foot_terrain PRIVATE hexapod_server_core)
    add_test(NAME foot_terrain COMMAND test_foot_terrain)

    add_executable(test_swing_trajectory tests/test_swing_trajectory.cpp)
    target_link_libraries(test_swing_trajectory PRIVATE hexapod_server_core)
    add_test(NAME swing_trajectory COMMAND test_swing_trajectory)

    add_executable(test_support_exchange_preview tests/test_support_exchange_preview.cpp)
    target_link_libraries(test_support_exchange_preview PRIVATE hexapod_server_core)
    add_test(NAME support_exchange_preview COMMAND test_support_exchange_preview)

    add_executable(test_measured_handoff_coordinator tests/test_measured_handoff_coordinator.cpp)
    target_link_libraries(test_measured_handoff_coordinator PRIVATE hexapod_server_core)
    add_test(NAME measured_handoff_coordinator COMMAND test_measured_handoff_coordinator)
    add_executable(test_body_foothold_planner tests/test_body_foothold_planner.cpp)
    target_link_libraries(test_body_foothold_planner PRIVATE hexapod_server_core)
    add_test(NAME body_foothold_planner COMMAND test_body_foothold_planner)

    add_executable(test_nav_executable_motion tests/test_nav_executable_motion.cpp)
    target_link_libraries(test_nav_executable_motion PRIVATE hexapod_server_core)
    add_test(NAME nav_executable_motion COMMAND test_nav_executable_motion)

    add_executable(test_nav_terrain_observation tests/test_nav_terrain_observation.cpp)
    target_link_libraries(test_nav_terrain_observation PRIVATE hexapod_server_core)
    add_test(NAME nav_terrain_observation COMMAND test_nav_terrain_observation)

    add_executable(test_nav_terrain_foothold_admission tests/test_nav_terrain_foothold_admission.cpp)
    target_link_libraries(test_nav_terrain_foothold_admission PRIVATE hexapod_server_core)
    add_test(NAME nav_terrain_foothold_admission COMMAND test_nav_terrain_foothold_admission)

    add_executable(test_nav_gait_obstacle_recovery tests/test_nav_gait_obstacle_recovery.cpp)
    target_link_libraries(test_nav_gait_obstacle_recovery PRIVATE hexapod_server_core)
    add_test(NAME nav_gait_obstacle_recovery COMMAND test_nav_gait_obstacle_recovery)

    add_executable(test_nav_executable_live_adapter tests/test_nav_executable_live_adapter.cpp)
    target_link_libraries(test_nav_executable_live_adapter PRIVATE hexapod_server_core)
    add_test(NAME nav_executable_live_adapter COMMAND test_nav_executable_live_adapter)

    add_executable(test_hardware_software_prep tests/test_hardware_software_prep.cpp)
    target_link_libraries(test_hardware_software_prep PRIVATE hexapod_server_core)
    add_test(NAME hardware_software_prep COMMAND test_hardware_software_prep)
    add_executable(test_disturbance_matrix tests/test_disturbance_matrix.cpp)
    target_link_libraries(test_disturbance_matrix PRIVATE hexapod_server_core)
    add_test(NAME disturbance_matrix COMMAND test_disturbance_matrix)

    add_executable(test_nav_terrain_live_adapter tests/test_nav_terrain_live_adapter.cpp)
    target_link_libraries(test_nav_terrain_live_adapter PRIVATE hexapod_server_core)
    add_test(NAME nav_terrain_live_adapter COMMAND test_nav_terrain_live_adapter)

    add_executable(test_nav_obstacle_live_adapter tests/test_nav_obstacle_live_adapter.cpp)
    target_link_libraries(test_nav_obstacle_live_adapter PRIVATE hexapod_server_core)
    add_test(NAME nav_obstacle_live_adapter COMMAND test_nav_obstacle_live_adapter)
    add_test(NAME qualify_handoff_verdicts COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_qualify_handoff_verdicts.py)

    add_executable(test_tripod_support_exchange tests/test_tripod_support_exchange.cpp)
    target_link_libraries(test_tripod_support_exchange PRIVATE hexapod_server_core)
    add_test(NAME tripod_support_exchange COMMAND test_tripod_support_exchange)

    add_executable(test_clearance_command_search tests/test_clearance_command_search.cpp)
    target_link_libraries(test_clearance_command_search PRIVATE hexapod_server_core)
    add_test(NAME clearance_command_search COMMAND test_clearance_command_search)

    add_executable(test_gait_params tests/test_gait_params.cpp)
    target_link_libraries(test_gait_params PRIVATE hexapod_server_core)
    add_test(NAME gait_params COMMAND test_gait_params)
    add_test(NAME gait_params_native_handoff
             COMMAND "${CMAKE_COMMAND}" -E env HEXAPOD_NATIVE_GAIT_HANDOFF_SCREEN=1
                     "$<TARGET_FILE:test_gait_params>")

    add_executable(test_body_controller_height_hold tests/test_body_controller_height_hold.cpp)
    target_link_libraries(test_body_controller_height_hold PRIVATE hexapod_server_core)
    add_test(NAME body_controller_height_hold COMMAND test_body_controller_height_hold)

    add_executable(test_nav_primitives tests/test_nav_primitives.cpp)
    target_link_libraries(test_nav_primitives PRIVATE hexapod_server_core)
    add_test(NAME nav_primitives COMMAND test_nav_primitives)

    add_executable(test_nav_locomotion_bridge tests/test_nav_locomotion_bridge.cpp)
    target_link_libraries(test_nav_locomotion_bridge PRIVATE hexapod_server_core)
    add_test(NAME nav_locomotion_bridge COMMAND test_nav_locomotion_bridge)

    add_executable(test_local_map tests/test_local_map.cpp)
    target_link_libraries(test_local_map PRIVATE hexapod_server_core)
    add_test(NAME local_map COMMAND test_local_map)

    add_executable(test_local_planner tests/test_local_planner.cpp)
    target_link_libraries(test_local_planner PRIVATE hexapod_server_core)
    add_test(NAME local_planner COMMAND test_local_planner)

    add_executable(test_navigation_manager tests/test_navigation_manager.cpp)
    target_link_libraries(test_navigation_manager PRIVATE hexapod_server_core)
    add_test(NAME navigation_manager COMMAND test_navigation_manager)

    add_executable(test_navigation_matrix_lidar tests/test_navigation_matrix_lidar.cpp)
    target_link_libraries(test_navigation_matrix_lidar PRIVATE hexapod_server_core)
    add_test(NAME navigation_matrix_lidar COMMAND test_navigation_matrix_lidar)

    add_executable(test_navigation_runtime tests/test_navigation_runtime.cpp)
    target_link_libraries(test_navigation_runtime PRIVATE hexapod_server_core)
    add_test(NAME navigation_runtime COMMAND test_navigation_runtime)

    add_executable(test_physics_sim_local_map_source tests/test_physics_sim_local_map_source.cpp)
    target_link_libraries(test_physics_sim_local_map_source PRIVATE hexapod_server_core)
    add_test(NAME physics_sim_local_map_source COMMAND test_physics_sim_local_map_source)

    add_executable(test_matrix_lidar_local_map_source tests/test_matrix_lidar_local_map_source.cpp)
    target_link_libraries(test_matrix_lidar_local_map_source PRIVATE hexapod_server_core)
    add_test(NAME matrix_lidar_local_map_source COMMAND test_matrix_lidar_local_map_source)

    add_executable(test_physics_sim_mapping_roundtrip tests/test_physics_sim_mapping_roundtrip.cpp)
    target_link_libraries(test_physics_sim_mapping_roundtrip PRIVATE hexapod_server_core)
    add_test(NAME physics_sim_mapping_roundtrip COMMAND test_physics_sim_mapping_roundtrip)

    add_executable(test_physics_sim_ik_wire_roundtrip tests/test_physics_sim_ik_wire_roundtrip.cpp)
    target_link_libraries(test_physics_sim_ik_wire_roundtrip PRIVATE hexapod_server_core)
    add_test(NAME physics_sim_ik_wire_roundtrip COMMAND test_physics_sim_ik_wire_roundtrip)

    add_executable(test_p0_tibia_command_attribution tests/test_p0_tibia_command_attribution.cpp)
    target_link_libraries(test_p0_tibia_command_attribution PRIVATE hexapod_server_core)
    target_compile_definitions(test_p0_tibia_command_attribution PRIVATE
        HEXAPOD_P3_SEQ_HISTORY_FIXTURE="${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/p3-seq-first-trip-history.json")
    add_test(NAME p0_tibia_command_attribution COMMAND test_p0_tibia_command_attribution)

    add_executable(test_p0_swing_planner_replay tests/test_p0_swing_planner_replay.cpp)
    target_link_libraries(test_p0_swing_planner_replay PRIVATE hexapod_server_core)
    target_compile_definitions(test_p0_swing_planner_replay PRIVATE
        HEXAPOD_P3_SEQ_HISTORY_FIXTURE="${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/p3-seq-first-trip-history.json"
        HEXAPOD_P0_SWING_PLANNER_FIXTURE="${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/p0-r2-swing-planner-v1.json")
    add_test(NAME p0_swing_planner_replay COMMAND test_p0_swing_planner_replay)

    add_executable(test_p0_commanded_foot_replay tests/test_p0_commanded_foot_replay.cpp)
    target_link_libraries(test_p0_commanded_foot_replay PRIVATE hexapod_server_core)
    target_compile_definitions(test_p0_commanded_foot_replay PRIVATE
        HEXAPOD_P3_SEQ_HISTORY_FIXTURE="${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/p3-seq-first-trip-history.json"
        HEXAPOD_P0_COMMANDED_FOOT_FIXTURE="${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/p0-r2-commanded-foot-v1.json"
        HEXAPOD_P0_NOMINAL_DEPARTURE_FIXTURE="${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/p0-r2-nominal-departure-v1.json"
        HEXAPOD_P0_DEPARTURE_THROUGH_HOLD_FIXTURE="${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/p0-r2-departure-through-hold-v1.json")
    add_test(NAME p0_commanded_foot_replay COMMAND test_p0_commanded_foot_replay)

    add_executable(test_p0_swing_decomp_replay tests/test_p0_swing_decomp_replay.cpp)
    target_link_libraries(test_p0_swing_decomp_replay PRIVATE hexapod_server_core)
    target_compile_definitions(test_p0_swing_decomp_replay PRIVATE
        HEXAPOD_P3_SEQ_HISTORY_FIXTURE="${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/p3-seq-first-trip-history.json"
        HEXAPOD_P0_SWING_DECOMP_FIXTURE="${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/p0-r2-swing-decomp-v2.json"
        HEXAPOD_P0_SWING_DECOMP_V3_FIXTURE="${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/p0-r2-swing-decomp-v3.json")
    add_test(NAME p0_swing_decomp_replay COMMAND test_p0_swing_decomp_replay)

    add_executable(test_p0_tip_over_replay tests/test_p0_tip_over_replay.cpp)
    target_link_libraries(test_p0_tip_over_replay PRIVATE hexapod_server_core)
    target_compile_definitions(test_p0_tip_over_replay PRIVATE
        HEXAPOD_P0_TIP_OVER_FIXTURE="${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/p0-seq-tip-over-forward-v1.json")
    add_test(NAME p0_tip_over_replay COMMAND test_p0_tip_over_replay)

    add_executable(test_p0_turn_traj_replay tests/test_p0_turn_traj_replay.cpp)
    target_link_libraries(test_p0_turn_traj_replay PRIVATE hexapod_server_core)
    target_compile_definitions(test_p0_turn_traj_replay PRIVATE
        HEXAPOD_P0_TURN_TRAJ_ISOLATED_FIXTURE="${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/p0-turn-traj-isolated-v1.json"
        HEXAPOD_P0_TURN_TRAJ_SEQUENTIAL_FIXTURE="${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/p0-turn-traj-sequential-v1.json")
    add_test(NAME p0_turn_traj_replay COMMAND test_p0_turn_traj_replay)

    add_executable(test_p0_turn_entry_replay tests/test_p0_turn_entry_replay.cpp)
    target_link_libraries(test_p0_turn_entry_replay PRIVATE hexapod_server_core)
    target_compile_definitions(test_p0_turn_entry_replay PRIVATE
        HEXAPOD_P0_TURN_ENTRY_ISOLATED_FIXTURE="${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/p0-turn-entry-isolated-v1.json"
        HEXAPOD_P0_TURN_ENTRY_SEQUENTIAL_FIXTURE="${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/p0-turn-entry-sequential-v1.json"
        HEXAPOD_P0_TURN_ENTRY_SEQUENTIAL_FAIL_FIXTURE="${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/p0-turn-entry-sequential-fail-v1.json")
    add_test(NAME p0_turn_entry_replay COMMAND test_p0_turn_entry_replay)

    add_executable(test_physics_sim_bridge_frame_conversion tests/test_physics_sim_bridge_frame_conversion.cpp)
    target_link_libraries(test_physics_sim_bridge_frame_conversion PRIVATE hexapod_server_core)
    add_test(NAME physics_sim_bridge_frame_conversion COMMAND test_physics_sim_bridge_frame_conversion)

    add_executable(test_physics_sim_bridge_state_correction tests/test_physics_sim_bridge_state_correction.cpp)
    target_link_libraries(test_physics_sim_bridge_state_correction PRIVATE hexapod_server_core)
    add_test(NAME physics_sim_bridge_state_correction COMMAND test_physics_sim_bridge_state_correction)

    add_executable(test_sim_hardware_bridge_continuity tests/test_sim_hardware_bridge_continuity.cpp)
    target_link_libraries(test_sim_hardware_bridge_continuity PRIVATE hexapod_server_core)
    add_test(NAME sim_hardware_bridge_continuity COMMAND test_sim_hardware_bridge_continuity)

    add_executable(test_robot_runtime_physics_sim_corrections tests/test_robot_runtime_physics_sim_corrections.cpp)
    target_link_libraries(test_robot_runtime_physics_sim_corrections PRIVATE hexapod_server_core)
    add_test(NAME robot_runtime_physics_sim_corrections COMMAND test_robot_runtime_physics_sim_corrections)

    add_executable(test_physics_sim_serve_zero_g_udp tests/test_physics_sim_serve_zero_g_udp.cpp)
    target_link_libraries(test_physics_sim_serve_zero_g_udp PRIVATE hexapod_server_core)
    add_test(NAME physics_sim_serve_zero_g_udp COMMAND test_physics_sim_serve_zero_g_udp)

    add_executable(test_physics_sim_server_initial_layout
        tests/test_physics_sim_server_initial_layout.cpp)
    target_link_libraries(test_physics_sim_server_initial_layout PRIVATE hexapod_server_core)
    add_test(NAME physics_sim_server_initial_layout COMMAND test_physics_sim_server_initial_layout)

    add_executable(test_scenario_body_height_margin tests/test_scenario_body_height_margin.cpp)
    target_link_libraries(test_scenario_body_height_margin PRIVATE hexapod_server_core)
    add_test(NAME scenario_body_height_margin COMMAND test_scenario_body_height_margin)

    set(_HEXAPOD_PHYSICS_SIM_EXE "${CMAKE_SOURCE_DIR}/../hexapod-physics-sim/build/hexapod-physics-sim")
    function(hexapod_add_live_physics_sim_test test_name target_name)
        add_test(
            NAME ${test_name}
            COMMAND ${CMAKE_COMMAND} -E env
                    HEXAPOD_PHYSICS_SIM_EXE=${_HEXAPOD_PHYSICS_SIM_EXE}
                    $<TARGET_FILE:${target_name}>)
        set_tests_properties(${test_name} PROPERTIES TIMEOUT 1800)
    endfunction()

    add_executable(test_physics_sim_walk_distance tests/test_physics_sim_walk_distance.cpp)
    add_executable(test_swing_clearance_census tests/test_swing_clearance_census.cpp)
    target_link_libraries(test_swing_clearance_census PRIVATE hexapod_server_core)
    add_test(NAME swing_clearance_census COMMAND test_swing_clearance_census)
    target_link_libraries(test_physics_sim_walk_distance PRIVATE hexapod_server_core)
    hexapod_add_live_physics_sim_test(physics_sim_walk_distance test_physics_sim_walk_distance)
    if(Python3_Interpreter_FOUND AND CMAKE_SYSTEM_NAME STREQUAL "Linux")
        add_test(NAME imu_physics_velocity_motion
            COMMAND ${CMAKE_COMMAND} -E env
                HEXAPOD_PHYSICS_SIM_EXE=${_HEXAPOD_PHYSICS_SIM_EXE}
                ${Python3_EXECUTABLE}
                ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_imu_physics_velocity_motion.py
                $<TARGET_FILE:test_physics_sim_walk_distance>)
        set_tests_properties(imu_physics_velocity_motion PROPERTIES TIMEOUT 180)
        add_test(NAME imu_physics_velocity_fault_campaign
            COMMAND ${CMAKE_COMMAND} -E env
                HEXAPOD_PHYSICS_SIM_EXE=${_HEXAPOD_PHYSICS_SIM_EXE}
                ${Python3_EXECUTABLE}
                ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_imu_physics_velocity_fault_campaign.py
                $<TARGET_FILE:test_physics_sim_walk_distance>)
        set_tests_properties(imu_physics_velocity_fault_campaign PROPERTIES TIMEOUT 300)
    endif()

    add_executable(test_physics_sim_exact_command_replay
        tests/test_physics_sim_exact_command_replay.cpp)
    target_link_libraries(test_physics_sim_exact_command_replay PRIVATE hexapod_server_core)
    set(_HEXAPOD_EXACT_REPLAY_FIXTURE
        "${CMAKE_SOURCE_DIR}/tests/fixtures/hexapod-commands-v16.txt")
    function(hexapod_add_exact_replay_test test_name)
        add_test(
            NAME ${test_name}
            COMMAND ${CMAKE_COMMAND} -E env
                    HEXAPOD_PHYSICS_SIM_EXE=${_HEXAPOD_PHYSICS_SIM_EXE}
                    HEXAPOD_EXACT_REPLAY_COMMANDS_IN=${_HEXAPOD_EXACT_REPLAY_FIXTURE}
                    HEXAPOD_EXACT_REPLAY_SOLVER_ITERATIONS=24
                    HEXAPOD_EXACT_REPLAY_ENFORCE_SAFETY_GATES=1
                    HEXAPOD_EXACT_REPLAY_ENFORCE_BEHAVIOR_GATES=1
                    ${ARGN}
                    $<TARGET_FILE:test_physics_sim_exact_command_replay>)
        set_tests_properties(${test_name} PROPERTIES TIMEOUT 1800)
    endfunction()
    hexapod_add_exact_replay_test(physics_sim_exact_command_replay)
    hexapod_add_exact_replay_test(physics_sim_exact_command_replay_120hz
        HEXAPOD_EXACT_REPLAY_PERIOD_US=8333)
    hexapod_add_exact_replay_test(physics_sim_exact_command_replay_240hz
        HEXAPOD_EXACT_REPLAY_PERIOD_US=4167)
    hexapod_add_exact_replay_test(physics_sim_exact_command_replay_480hz
        HEXAPOD_EXACT_REPLAY_PERIOD_US=2083)

    # Diagnostic-only: forced 3-stance / 3-swing stroke with extra-stance off.
    add_executable(test_physics_sim_tripod_stroke_probe
        tests/test_physics_sim_tripod_stroke_probe.cpp)
    target_link_libraries(test_physics_sim_tripod_stroke_probe PRIVATE hexapod_server_core)

    # Strict 60-second proximal stability and performance gate at production
    # body height.
    add_executable(test_physics_sim_proximal_stand_acceptance
        tests/test_physics_sim_proximal_stand_acceptance.cpp)
    target_link_libraries(test_physics_sim_proximal_stand_acceptance PRIVATE hexapod_server_core)
    hexapod_add_live_physics_sim_test(
        physics_sim_proximal_stand_acceptance
        test_physics_sim_proximal_stand_acceptance)

    add_executable(test_physics_sim_walk_entry_tracking tests/test_physics_sim_walk_entry_tracking.cpp)
    target_link_libraries(test_physics_sim_walk_entry_tracking PRIVATE hexapod_server_core)
    hexapod_add_live_physics_sim_test(physics_sim_walk_entry_tracking test_physics_sim_walk_entry_tracking)

    add_executable(test_physics_sim_walk_stability tests/test_physics_sim_walk_stability.cpp)
    target_link_libraries(test_physics_sim_walk_stability PRIVATE hexapod_server_core)
    hexapod_add_live_physics_sim_test(physics_sim_walk_stability test_physics_sim_walk_stability)

    add_executable(test_gravity_feedforward_stand_quiescence tests/test_gravity_feedforward_stand_quiescence.cpp)
    target_link_libraries(test_gravity_feedforward_stand_quiescence PRIVATE hexapod_server_core)
    hexapod_add_live_physics_sim_test(physics_feedforward_stand_quiescence test_gravity_feedforward_stand_quiescence)

    add_executable(test_physics_sim_turn_foot_clearance tests/test_physics_sim_turn_foot_clearance.cpp)
    target_link_libraries(test_physics_sim_turn_foot_clearance PRIVATE hexapod_server_core)
    hexapod_add_live_physics_sim_test(physics_sim_turn_foot_clearance test_physics_sim_turn_foot_clearance)

    add_executable(test_physics_sim_oblique_walk_clearance tests/test_physics_sim_oblique_walk_clearance.cpp)
    target_link_libraries(test_physics_sim_oblique_walk_clearance PRIVATE hexapod_server_core)
    hexapod_add_live_physics_sim_test(physics_sim_oblique_walk_clearance test_physics_sim_oblique_walk_clearance)

    add_executable(test_physics_sim_turn_raw_contact_loss tests/test_physics_sim_turn_raw_contact_loss.cpp)
    target_link_libraries(test_physics_sim_turn_raw_contact_loss PRIVATE hexapod_server_core)
    hexapod_add_live_physics_sim_test(physics_sim_turn_raw_contact_loss test_physics_sim_turn_raw_contact_loss)

    add_executable(test_physics_sim_slow_fwd_walk_foot_clearance tests/test_physics_sim_slow_fwd_walk_foot_clearance.cpp)
    target_link_libraries(test_physics_sim_slow_fwd_walk_foot_clearance PRIVATE hexapod_server_core)
    hexapod_add_live_physics_sim_test(physics_sim_slow_fwd_walk_foot_clearance test_physics_sim_slow_fwd_walk_foot_clearance)

    add_executable(test_physics_sim_wave_slow_walk_foot_clearance tests/test_physics_sim_wave_slow_walk_foot_clearance.cpp)
    target_link_libraries(test_physics_sim_wave_slow_walk_foot_clearance PRIVATE hexapod_server_core)
    hexapod_add_live_physics_sim_test(physics_sim_wave_slow_walk_foot_clearance test_physics_sim_wave_slow_walk_foot_clearance)

    add_executable(test_physics_sim_slow_fwd_walk_contact_loss tests/test_physics_sim_slow_fwd_walk_contact_loss.cpp)
    target_link_libraries(test_physics_sim_slow_fwd_walk_contact_loss PRIVATE hexapod_server_core)
    hexapod_add_live_physics_sim_test(physics_sim_slow_fwd_walk_contact_loss test_physics_sim_slow_fwd_walk_contact_loss)

    add_executable(test_physics_sim_tripod_support_baseline tests/test_physics_sim_tripod_support_baseline.cpp)
    target_link_libraries(test_physics_sim_tripod_support_baseline PRIVATE hexapod_server_core)
    hexapod_add_live_physics_sim_test(physics_sim_tripod_support_baseline test_physics_sim_tripod_support_baseline)

    add_executable(test_physics_sim_nav_waypoints tests/test_physics_sim_nav_waypoints.cpp)
    target_link_libraries(test_physics_sim_nav_waypoints PRIVATE hexapod_server_core)
    hexapod_add_live_physics_sim_test(physics_sim_nav_waypoints test_physics_sim_nav_waypoints)

    add_executable(test_physics_sim_navigation_acceptance tests/test_physics_sim_navigation_acceptance.cpp)
    target_link_libraries(test_physics_sim_navigation_acceptance PRIVATE hexapod_server_core)
    hexapod_add_live_physics_sim_test(physics_sim_navigation_acceptance test_physics_sim_navigation_acceptance)
    add_test(
        NAME physics_sim_navigation_directional
        COMMAND ${CMAKE_COMMAND} -E env
                HEXAPOD_PHYSICS_SIM_EXE=${_HEXAPOD_PHYSICS_SIM_EXE}
                $<TARGET_FILE:test_physics_sim_navigation_acceptance> --interactive-profile-cardinal)
    set_tests_properties(physics_sim_navigation_directional PROPERTIES TIMEOUT 1800)

    add_executable(test_virtual_gamepad_controller tests/test_virtual_gamepad_controller.cpp)
    target_link_libraries(test_virtual_gamepad_controller PRIVATE hexapod_server_core)
    add_test(NAME virtual_gamepad_controller COMMAND test_virtual_gamepad_controller)

    add_executable(test_scenario_driver_validation tests/test_scenario_driver_validation.cpp)
    target_link_libraries(test_scenario_driver_validation PRIVATE hexapod_server_core)
    add_test(NAME scenario_driver_validation COMMAND test_scenario_driver_validation)

    add_executable(test_simple_estimator_ground_plane tests/test_simple_estimator_ground_plane.cpp)
    target_link_libraries(test_simple_estimator_ground_plane PRIVATE hexapod_server_core)
    add_test(NAME simple_estimator_ground_plane COMMAND test_simple_estimator_ground_plane)

    add_executable(test_physics_sim_estimator tests/test_physics_sim_estimator.cpp)
    target_link_libraries(test_physics_sim_estimator PRIVATE hexapod_server_core)
    add_test(NAME physics_sim_estimator COMMAND test_physics_sim_estimator)

    add_executable(test_body_controller_velocity tests/test_body_controller_velocity.cpp)
    target_link_libraries(test_body_controller_velocity PRIVATE hexapod_server_core)
    add_test(NAME body_controller_velocity COMMAND test_body_controller_velocity)

    add_executable(test_foot_planners_velocity_blend tests/test_foot_planners_velocity_blend.cpp)
    target_link_libraries(test_foot_planners_velocity_blend PRIVATE hexapod_server_core)
    add_test(NAME foot_planners_velocity_blend COMMAND test_foot_planners_velocity_blend)
    add_executable(test_native_motion_tracking_screen tests/test_native_motion_tracking_screen.cpp)
    target_link_libraries(test_native_motion_tracking_screen PRIVATE hexapod_server_core)
    add_test(NAME native_motion_tracking_screen COMMAND test_native_motion_tracking_screen)
    add_executable(test_native_completed_base_cache tests/test_native_completed_base_cache.cpp)
    target_compile_options(test_native_completed_base_cache PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_native_completed_base_cache PRIVATE hexapod_server_core)
    add_test(NAME native_completed_base_cache COMMAND test_native_completed_base_cache)
    add_executable(test_native_completed_control tests/test_native_completed_control.cpp)
    target_compile_options(test_native_completed_control PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_native_completed_control PRIVATE hexapod_server_core)
    add_test(NAME native_completed_control COMMAND test_native_completed_control)
    add_executable(test_native_yaw_normalization tests/test_native_yaw_normalization.cpp)
    target_link_libraries(test_native_yaw_normalization PRIVATE hexapod_server_core)
    add_test(NAME native_yaw_normalization COMMAND test_native_yaw_normalization)
    set_tests_properties(native_yaw_normalization PROPERTIES
        ENVIRONMENT "HEXAPOD_NATIVE_YAW_NORMALIZATION_SCREEN=1;HEXAPOD_NATIVE_MOTION_PI_SCREEN=1;HEXAPOD_NATIVE_FOOT_TRACKING_SCREEN=1")
    if(UNIX)
        add_test(NAME foot_planners_native_velocity_error_screen COMMAND test_foot_planners_velocity_blend --native-error-screen)
    endif()

    add_executable(test_locomotion_pose_and_stability tests/test_locomotion_pose_and_stability.cpp)
    target_link_libraries(test_locomotion_pose_and_stability PRIVATE hexapod_server_core)
    add_test(NAME locomotion_pose_and_stability COMMAND test_locomotion_pose_and_stability)

    add_executable(test_toml_parser_sections tests/test_toml_parser_sections.cpp)
    target_link_libraries(test_toml_parser_sections PRIVATE hexapod_server_core)
    add_test(NAME toml_parser_sections COMMAND test_toml_parser_sections)

    add_executable(test_cli_mode_selection tests/test_cli_mode_selection.cpp)
    target_link_libraries(test_cli_mode_selection PRIVATE hexapod_server_core)
    add_test(NAME cli_mode_selection COMMAND test_cli_mode_selection)

    add_executable(test_command_channel tests/test_command_channel.cpp)
    target_link_libraries(test_command_channel PRIVATE hexapod_server_core)
    add_test(NAME command_channel COMMAND test_command_channel)

    add_executable(test_interactive_input_mapper tests/test_interactive_input_mapper.cpp)
    target_link_libraries(test_interactive_input_mapper PRIVATE hexapod_server_core)
    add_test(NAME interactive_input_mapper COMMAND test_interactive_input_mapper)
    add_executable(test_transport_components tests/test_transport_components.cpp)
    target_link_libraries(test_transport_components PRIVATE hexapod_server_core)
    add_test(NAME transport_components COMMAND test_transport_components)

    add_executable(test_freshness_policy tests/test_freshness_policy.cpp)
    target_link_libraries(test_freshness_policy PRIVATE hexapod_server_core)
    add_test(NAME freshness_policy COMMAND test_freshness_policy)

    add_executable(test_robot_runtime_freshness_gate_matrix tests/test_robot_runtime_freshness_gate_matrix.cpp)
    target_link_libraries(test_robot_runtime_freshness_gate_matrix PRIVATE hexapod_server_core)
    add_test(NAME robot_runtime_freshness_gate_matrix COMMAND test_robot_runtime_freshness_gate_matrix)

    add_executable(test_runtime_helpers tests/test_runtime_helpers.cpp)
    target_link_libraries(test_runtime_helpers PRIVATE hexapod_server_core)
    add_test(NAME runtime_helpers COMMAND test_runtime_helpers)

    add_executable(test_visualiser_telemetry tests/test_visualiser_telemetry.cpp)
    target_link_libraries(test_visualiser_telemetry PRIVATE hexapod_server_core)
    add_test(NAME visualiser_telemetry COMMAND test_visualiser_telemetry)

    add_executable(test_shutdown_summary_logging tests/test_shutdown_summary_logging.cpp)
    target_link_libraries(test_shutdown_summary_logging PRIVATE hexapod_server_core)
    add_test(NAME shutdown_summary_logging COMMAND test_shutdown_summary_logging)

    add_executable(test_runtime_teardown_logging tests/test_runtime_teardown_logging.cpp)
    target_link_libraries(test_runtime_teardown_logging PRIVATE hexapod_server_core)
    add_test(NAME runtime_teardown_logging COMMAND test_runtime_teardown_logging)

    add_executable(test_runtime_diagnostics_reporter tests/test_runtime_diagnostics_reporter.cpp)
    target_link_libraries(test_runtime_diagnostics_reporter PRIVATE hexapod_server_core)
    add_test(NAME runtime_diagnostics_reporter COMMAND test_runtime_diagnostics_reporter)

    add_executable(test_geometry_profile_service tests/test_geometry_profile_service.cpp)
    target_link_libraries(test_geometry_profile_service PRIVATE hexapod_server_core)
    add_test(NAME geometry_profile_service COMMAND test_geometry_profile_service)
    add_executable(test_calibration_probe_fit tests/test_calibration_probe_fit.cpp)
    target_link_libraries(test_calibration_probe_fit PRIVATE hexapod_server_core)
    add_test(NAME calibration_probe_fit COMMAND test_calibration_probe_fit)

    add_executable(test_protocol_command_metadata tests/test_protocol_command_metadata.cpp)
    target_link_libraries(test_protocol_command_metadata PRIVATE hexapod_server_core)
    add_test(NAME protocol_command_metadata COMMAND test_protocol_command_metadata)

    add_executable(test_telemetry_json_serialization tests/test_telemetry_json_serialization.cpp)
    target_link_libraries(test_telemetry_json_serialization PRIVATE hexapod_server_core)
    add_test(NAME telemetry_json_serialization COMMAND test_telemetry_json_serialization)
    add_executable(test_sonar_height_aid tests/test_sonar_height_aid.cpp)
    add_executable(test_practical_local_v1_baseline tests/test_practical_local_v1_baseline.cpp)
    target_link_libraries(test_practical_local_v1_baseline PRIVATE hexapod_server_core)
    add_test(NAME practical_local_v1_baseline COMMAND test_practical_local_v1_baseline)
    add_executable(test_practical_local_estimator tests/test_practical_local_estimator.cpp)
    target_include_directories(test_practical_local_estimator PRIVATE tests)
    target_link_libraries(test_practical_local_estimator PRIVATE hexapod_server_core Threads::Threads)
    add_test(NAME practical_local_estimator COMMAND test_practical_local_estimator)
    add_executable(test_practical_local_replay tests/test_practical_local_replay.cpp)
    target_include_directories(test_practical_local_replay PRIVATE tests)
    target_link_libraries(test_practical_local_replay PRIVATE hexapod_server_core Threads::Threads)
    add_test(NAME practical_local_replay COMMAND test_practical_local_replay)
    add_executable(test_practical_joint_geometry tests/test_practical_joint_geometry.cpp)
    target_include_directories(test_practical_joint_geometry PRIVATE tests)
    target_link_libraries(test_practical_joint_geometry PRIVATE hexapod_server_core Threads::Threads)
    add_test(NAME practical_joint_geometry COMMAND test_practical_joint_geometry)
    add_executable(test_practical_joint_motion tests/test_practical_joint_motion.cpp)
    target_include_directories(test_practical_joint_motion PRIVATE tests)
    target_link_libraries(test_practical_joint_motion PRIVATE hexapod_server_core Threads::Threads)
    add_test(NAME practical_joint_motion COMMAND test_practical_joint_motion)
    add_executable(test_practical_joint_worker tests/test_practical_joint_worker.cpp)
    target_include_directories(test_practical_joint_worker PRIVATE tests)
    target_link_libraries(test_practical_joint_worker PRIVATE hexapod_server_core Threads::Threads)
    add_test(NAME practical_joint_worker COMMAND test_practical_joint_worker)
    add_executable(test_practical_joint_soak tests/test_practical_joint_soak.cpp)
    target_include_directories(test_practical_joint_soak PRIVATE tests)
    target_link_libraries(test_practical_joint_soak PRIVATE hexapod_server_core Threads::Threads)
    add_test(NAME practical_joint_soak COMMAND test_practical_joint_soak)
    add_executable(test_practical_joint_boundaries tests/test_practical_joint_boundaries.cpp)
    target_include_directories(test_practical_joint_boundaries PRIVATE tests)
    target_link_libraries(test_practical_joint_boundaries PRIVATE hexapod_server_core Threads::Threads)
    add_test(NAME practical_joint_boundaries COMMAND test_practical_joint_boundaries)
    add_executable(test_practical_joint_joiner tests/test_practical_joint_joiner.cpp)
    target_include_directories(test_practical_joint_joiner PRIVATE tests)
    target_link_libraries(test_practical_joint_joiner PRIVATE hexapod_server_core Threads::Threads)
    add_test(NAME practical_joint_joiner COMMAND test_practical_joint_joiner)
    add_executable(test_practical_native_context tests/test_practical_native_context.cpp)
    target_include_directories(test_practical_native_context PRIVATE tests)
    target_link_libraries(test_practical_native_context PRIVATE hexapod_server_core Threads::Threads)
    add_test(NAME practical_native_context COMMAND test_practical_native_context)
    add_executable(test_practical_vertical_acceleration tests/test_practical_vertical_acceleration.cpp)
    target_include_directories(test_practical_vertical_acceleration PRIVATE tests)
    target_link_libraries(test_practical_vertical_acceleration PRIVATE hexapod_server_core Threads::Threads)
    add_test(NAME practical_vertical_acceleration COMMAND test_practical_vertical_acceleration)
    add_test(NAME native_timing_sidecar COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_timing_sidecar.py)
    add_executable(test_practical_multirate_height tests/test_practical_multirate_height.cpp)
    target_include_directories(test_practical_multirate_height PRIVATE tests)
    target_link_libraries(test_practical_multirate_height PRIVATE hexapod_server_core Threads::Threads)
    add_test(NAME practical_multirate_height COMMAND test_practical_multirate_height)
    add_executable(test_practical_multirate_height_development tests/test_practical_multirate_height_development.cpp)
    target_include_directories(test_practical_multirate_height_development PRIVATE tests)
    target_link_libraries(test_practical_multirate_height_development PRIVATE hexapod_server_core Threads::Threads)
    add_test(NAME practical_multirate_height_development COMMAND test_practical_multirate_height_development)
    set_tests_properties(practical_multirate_height_development PROPERTIES
        PASS_REGULAR_EXPRESSION "\"all_development_gates_passed\":true")
    add_executable(test_practical_multirate_worker tests/test_practical_multirate_worker.cpp)
    target_include_directories(test_practical_multirate_worker PRIVATE tests)
    target_link_libraries(test_practical_multirate_worker PRIVATE hexapod_server_core Threads::Threads)
    add_test(NAME practical_multirate_worker COMMAND test_practical_multirate_worker)
    add_executable(test_practical_body_flow tests/test_practical_body_flow.cpp)
    target_include_directories(test_practical_body_flow PRIVATE tests)
    target_link_libraries(test_practical_body_flow PRIVATE hexapod_server_core Threads::Threads)
    add_test(NAME practical_body_flow COMMAND test_practical_body_flow)
    add_executable(test_practical_body_flow_development tests/test_practical_body_flow_development.cpp)
    target_include_directories(test_practical_body_flow_development PRIVATE tests)
    target_link_libraries(test_practical_body_flow_development PRIVATE hexapod_server_core Threads::Threads)
    add_test(NAME practical_body_flow_development COMMAND test_practical_body_flow_development)
    set_tests_properties(practical_body_flow_development PROPERTIES
        PASS_REGULAR_EXPRESSION "\"all_development_gates_passed\":true")
    add_executable(test_practical_body_flow_worker tests/test_practical_body_flow_worker.cpp)
    target_include_directories(test_practical_body_flow_worker PRIVATE tests)
    target_link_libraries(test_practical_body_flow_worker PRIVATE hexapod_server_core Threads::Threads)
    add_test(NAME practical_body_flow_worker COMMAND test_practical_body_flow_worker)
    add_executable(test_practical_body_flow_telemetry tests/test_practical_body_flow_telemetry.cpp
        ../hexapod-opengl-visualiser/src/parsing/practical_local_observation.cpp
        ../hexapod-opengl-visualiser/src/parsing/json_extract.cpp)
    target_include_directories(test_practical_body_flow_telemetry PRIVATE tests ../hexapod-opengl-visualiser/include)
    target_link_libraries(test_practical_body_flow_telemetry PRIVATE hexapod_server_core Threads::Threads)
    add_test(NAME practical_body_flow_telemetry COMMAND test_practical_body_flow_telemetry)
    add_executable(score_practical_body_flow_holdout tools/score_practical_body_flow_holdout.cpp)
    target_include_directories(score_practical_body_flow_holdout PRIVATE tests)
    target_link_libraries(score_practical_body_flow_holdout PRIVATE hexapod_server_core Threads::Threads)
    add_executable(test_practical_tail_region tests/test_practical_tail_region.cpp)
    add_test(NAME practical_tail_region COMMAND test_practical_tail_region)
    add_executable(test_practical_exposure_distribution tests/test_practical_exposure_distribution.cpp)
    target_include_directories(test_practical_exposure_distribution PRIVATE tests)
    target_link_libraries(test_practical_exposure_distribution PRIVATE hexapod_server_core Threads::Threads)
    add_test(NAME practical_exposure_distribution COMMAND test_practical_exposure_distribution)
    add_executable(test_practical_tail_density tests/test_practical_tail_density.cpp)
    target_include_directories(test_practical_tail_density PRIVATE tests)
    target_link_libraries(test_practical_tail_density PRIVATE hexapod_server_core Threads::Threads)
    add_test(NAME practical_tail_density COMMAND test_practical_tail_density)
    add_executable(test_practical_tail_concurrency tests/test_practical_tail_concurrency.cpp)
    target_include_directories(test_practical_tail_concurrency PRIVATE tests)
    target_link_libraries(test_practical_tail_concurrency PRIVATE hexapod_server_core Threads::Threads)
    add_test(NAME practical_tail_concurrency COMMAND test_practical_tail_concurrency)
    add_executable(bench_practical_tail_density tools/bench_practical_tail_density.cpp)
    target_include_directories(bench_practical_tail_density PRIVATE tests)
    target_link_libraries(bench_practical_tail_density PRIVATE hexapod_server_core Threads::Threads)
    add_executable(test_practical_tail_episode tests/test_practical_tail_episode.cpp)
    target_include_directories(test_practical_tail_episode PRIVATE tests)
    target_link_libraries(test_practical_tail_episode PRIVATE hexapod_server_core Threads::Threads)
    add_test(NAME practical_tail_episode COMMAND test_practical_tail_episode)
    add_executable(bench_practical_tail_episode tools/bench_practical_tail_episode.cpp)
    target_include_directories(bench_practical_tail_episode PRIVATE tests)
    target_link_libraries(bench_practical_tail_episode PRIVATE hexapod_server_core Threads::Threads)
    add_test(NAME practical_tail_episode_replay COMMAND bench_practical_tail_episode --self-test)
    add_executable(test_practical_calibration_power tests/test_practical_calibration_power.cpp)
    add_test(NAME practical_calibration_power COMMAND test_practical_calibration_power)
    add_executable(test_practical_calibrated_outputs tests/test_practical_calibrated_outputs.cpp)
    target_include_directories(test_practical_calibrated_outputs PRIVATE tests)
    target_link_libraries(test_practical_calibrated_outputs PRIVATE hexapod_server_core Threads::Threads)
    add_test(NAME practical_calibrated_outputs COMMAND test_practical_calibrated_outputs)
    add_executable(test_practical_calibrated_output_adapter tests/test_practical_calibrated_output_adapter.cpp)
    target_include_directories(test_practical_calibrated_output_adapter PRIVATE tests)
    target_link_libraries(test_practical_calibrated_output_adapter PRIVATE hexapod_server_core Threads::Threads)
    add_test(NAME practical_calibrated_output_adapter COMMAND test_practical_calibrated_output_adapter)
    add_executable(test_practical_block_regions tests/test_practical_block_regions.cpp)
    target_include_directories(test_practical_block_regions PRIVATE tests)
    target_link_libraries(test_practical_block_regions PRIVATE hexapod_server_core Threads::Threads)
    add_test(NAME practical_block_regions COMMAND test_practical_block_regions)
    add_executable(bench_practical_block_outputs tools/bench_practical_block_outputs.cpp)
    target_include_directories(bench_practical_block_outputs PRIVATE tests)
    target_link_libraries(bench_practical_block_outputs PRIVATE hexapod_server_core Threads::Threads)
    add_test(NAME practical_block_episode_replay COMMAND bench_practical_block_outputs --self-test)
    add_test(NAME practical_block_holdout_runner COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_practical_block_holdout_runner.py)
    add_executable(bench_practical_block_server tools/bench_practical_block_server.cpp)
    target_include_directories(bench_practical_block_server PRIVATE tests)
    target_link_libraries(bench_practical_block_server PRIVATE hexapod_server_core Threads::Threads)
    add_executable(test_practical_block_bias_limit tests/test_practical_block_bias_limit.cpp)
    target_include_directories(test_practical_block_bias_limit PRIVATE tests)
    target_link_libraries(test_practical_block_bias_limit PRIVATE hexapod_server_core Threads::Threads)
    add_test(NAME practical_block_bias_limit COMMAND test_practical_block_bias_limit)
    add_executable(test_practical_block_recovery tests/test_practical_block_recovery.cpp)
    target_include_directories(test_practical_block_recovery PRIVATE tests)
    target_link_libraries(test_practical_block_recovery PRIVATE hexapod_server_core Threads::Threads)
    add_test(NAME practical_block_recovery COMMAND test_practical_block_recovery)
    add_executable(test_practical_block_source tests/test_practical_block_source.cpp
        ../hexapod-opengl-visualiser/src/parsing/practical_local_observation.cpp
        ../hexapod-opengl-visualiser/src/parsing/json_extract.cpp)
    target_include_directories(test_practical_block_source PRIVATE tests ../hexapod-opengl-visualiser/include)
    target_link_libraries(test_practical_block_source PRIVATE hexapod_server_core Threads::Threads)
    add_test(NAME practical_block_source COMMAND test_practical_block_source)
    add_executable(test_practical_v1_equivalence tests/test_practical_v1_equivalence.cpp)
    target_include_directories(test_practical_v1_equivalence PRIVATE tests)
    target_link_libraries(test_practical_v1_equivalence PRIVATE hexapod_practical_observation_v1)
    add_test(NAME practical_v1_equivalence COMMAND test_practical_v1_equivalence)
    add_test(NAME practical_v1_source_fidelity COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_practical_v1_source_fidelity.py)
    add_executable(test_practical_native_evidence tests/test_practical_native_evidence.cpp)
    target_link_libraries(test_practical_native_evidence PRIVATE hexapod_server_core)
    add_test(NAME practical_native_evidence COMMAND test_practical_native_evidence)
    add_executable(test_practical_native_intervals tests/test_practical_native_intervals.cpp)
    target_link_libraries(test_practical_native_intervals PRIVATE hexapod_practical_observation_v1)
    add_test(NAME practical_native_intervals COMMAND test_practical_native_intervals)
    add_executable(test_practical_native_history tests/test_practical_native_history.cpp)
    target_include_directories(test_practical_native_history PRIVATE tests)
    target_compile_options(test_practical_native_history PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_practical_native_history PRIVATE hexapod_practical_observation_v1)
    add_test(NAME practical_native_history COMMAND test_practical_native_history)
    add_executable(test_practical_native_history_views tests/test_practical_native_history_views.cpp)
    target_include_directories(test_practical_native_history_views PRIVATE tests)
    target_compile_options(test_practical_native_history_views PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_practical_native_history_views PRIVATE hexapod_practical_observation_v1 Threads::Threads)
    add_test(NAME practical_native_history_views COMMAND test_practical_native_history_views)
    add_executable(test_practical_native_geometry tests/test_practical_native_geometry.cpp)
    target_include_directories(test_practical_native_geometry PRIVATE tests)
    target_compile_options(test_practical_native_geometry PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_practical_native_geometry PRIVATE hexapod_practical_observation_v1)
    add_test(NAME practical_native_geometry COMMAND test_practical_native_geometry)
    add_executable(test_practical_native_worker tests/test_practical_native_worker.cpp)
    target_include_directories(test_practical_native_worker PRIVATE tests)
    target_compile_options(test_practical_native_worker PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_practical_native_worker PRIVATE hexapod_practical_observation_v1 Threads::Threads)
    add_test(NAME practical_native_worker COMMAND test_practical_native_worker)
    set_tests_properties(practical_native_worker PROPERTIES TIMEOUT 45)
    add_executable(test_practical_native_physical tests/test_practical_native_physical.cpp)
    target_include_directories(test_practical_native_physical PRIVATE tests)
    target_compile_options(test_practical_native_physical PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_practical_native_physical PRIVATE hexapod_practical_observation_v1)
    add_test(NAME practical_native_physical COMMAND test_practical_native_physical)
    add_executable(test_practical_native_vertical tests/test_practical_native_vertical.cpp)
    target_include_directories(test_practical_native_vertical PRIVATE tests)
    target_compile_options(test_practical_native_vertical PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_practical_native_vertical PRIVATE hexapod_practical_observation_v1)
    add_test(NAME practical_native_vertical COMMAND test_practical_native_vertical)
    set_tests_properties(practical_native_vertical PROPERTIES TIMEOUT 45)
    add_executable(test_practical_native_pipeline tests/test_practical_native_pipeline.cpp)
    target_include_directories(test_practical_native_pipeline PRIVATE tests)
    target_compile_options(test_practical_native_pipeline PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_practical_native_pipeline PRIVATE hexapod_practical_observation_v1 Threads::Threads)
    add_test(NAME practical_native_pipeline COMMAND test_practical_native_pipeline)
    set_tests_properties(practical_native_pipeline PROPERTIES TIMEOUT 45)
    add_test(NAME practical_native_pipeline_long COMMAND test_practical_native_pipeline --long-replay)
    # 600 s event-time outer-set replay; wall-clock harness timeout is not the
    # unchanged 50 ms per-cycle native processing/deadline acceptance gate.
    set_tests_properties(practical_native_pipeline_long PROPERTIES TIMEOUT 480)
    add_executable(test_native_scheduled_long tests/test_native_scheduled_long.cpp)
    target_include_directories(test_native_scheduled_long PRIVATE tests)
    target_compile_options(test_native_scheduled_long PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_native_scheduled_long PRIVATE hexapod_practical_observation_v1 Threads::Threads)
    add_test(NAME native_scheduled_session COMMAND test_native_scheduled_long)
    add_test(NAME native_scheduled_session_long COMMAND test_native_scheduled_long --long)
    set_tests_properties(native_scheduled_session_long PROPERTIES TIMEOUT 480)
    add_executable(test_native_set_observation tests/test_native_set_observation.cpp)
    add_executable(test_native_set_control_aid tests/test_native_set_control_aid.cpp)
    target_include_directories(test_native_set_control_aid PRIVATE tests)
    target_compile_options(test_native_set_control_aid PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_native_set_control_aid PRIVATE hexapod_server_core)
    add_test(NAME native_set_control_aid COMMAND test_native_set_control_aid)
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    add_executable(test_native_set_control_physics tests/test_native_set_control_physics.cpp)
    file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-control-physics-development-v1.json" NATIVE_CONTROL_PHYSICS_CONTRACT_HASH)
    file(SHA256 "${_HEXAPOD_GATES_DEFAULT_JSON}" NATIVE_CONTROL_PHYSICS_LIMITS_HASH)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
        "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-control-physics-development-v1.json" "${_HEXAPOD_GATES_DEFAULT_JSON}")
    target_compile_definitions(test_native_set_control_physics PRIVATE NATIVE_CONTROL_PHYSICS_CONTRACT_SHA256="${NATIVE_CONTROL_PHYSICS_CONTRACT_HASH}"
        NATIVE_CONTROL_PHYSICS_CONTRACT_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-control-physics-development-v1.json"
        NATIVE_CONTROL_PHYSICS_LIMITS_PATH="${_HEXAPOD_GATES_DEFAULT_JSON}" NATIVE_CONTROL_PHYSICS_LIMITS_SHA256="${NATIVE_CONTROL_PHYSICS_LIMITS_HASH}")
    target_compile_options(test_native_set_control_physics PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_native_set_control_physics PRIVATE hexapod_server_core hexapod_test_support nlohmann_json::nlohmann_json OpenSSL::Crypto)
    add_test(NAME native_set_control_physics_stand COMMAND ${CMAKE_COMMAND} -E env
        HEXAPOD_PHYSICS_SIM_EXE=${_HEXAPOD_PHYSICS_SIM_EXE} $<TARGET_FILE:test_native_set_control_physics> --case stand)
    set_tests_properties(native_set_control_physics_stand PROPERTIES TIMEOUT 180)
    add_test(NAME native_set_control_physics_bias_detection COMMAND ${CMAKE_COMMAND} -E env
        HEXAPOD_PHYSICS_SIM_EXE=${_HEXAPOD_PHYSICS_SIM_EXE} $<TARGET_FILE:test_native_set_control_physics>
        --case stand --height-bias .02 --expect-bias-detection)
    set_tests_properties(native_set_control_physics_bias_detection PROPERTIES TIMEOUT 180)
    add_executable(audit_native_physics_domain tools/audit_native_physics_domain.cpp)
    target_include_directories(audit_native_physics_domain PRIVATE tests include ../hexapod-common/include)
    file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/tests/support/native_qualification_adapter.hpp" NATIVE_DOMAIN_MODEL_SOURCE_HASH)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/tests/support/native_qualification_adapter.hpp")
    target_compile_definitions(audit_native_physics_domain PRIVATE NATIVE_DOMAIN_MODEL_SOURCE_SHA256="${NATIVE_DOMAIN_MODEL_SOURCE_HASH}")
    target_compile_options(audit_native_physics_domain PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(audit_native_physics_domain PRIVATE nlohmann_json::nlohmann_json OpenSSL::Crypto)
    add_test(NAME native_physics_domain_audit COMMAND audit_native_physics_domain --self-test)
    add_executable(generate_native_gait_packets tools/generate_native_gait_packets.cpp)
    target_compile_options(generate_native_gait_packets PRIVATE -Wall -Wextra -Werror)
    # E12's independent operation replay explicitly excludes fused/fast math.
    target_compile_options(generate_native_gait_packets PRIVATE -fno-fast-math -ffp-contract=off)
    foreach(_part FORWARD GENERATOR)
        if(_part STREQUAL "FORWARD")
            set(_source tools/support/native_gait_forward.hpp)
        else()
            set(_source tools/generate_native_gait_packets.cpp)
        endif()
        file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/${_source}" _source_hash)
        set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/${_source}")
        target_compile_definitions(generate_native_gait_packets PRIVATE NATIVE_POSITION_${_part}_SOURCE_SHA256="${_source_hash}")
    endforeach()
    target_link_libraries(generate_native_gait_packets PRIVATE nlohmann_json::nlohmann_json OpenSSL::Crypto)
    add_test(NAME native_gait_forward_model COMMAND generate_native_gait_packets --self-test)
    add_executable(test_native_exposure_transport tests/test_native_exposure_transport.cpp)
    target_include_directories(test_native_exposure_transport PRIVATE tests)
    target_compile_options(test_native_exposure_transport PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_native_exposure_transport PRIVATE hexapod_practical_observation_v1)
    add_test(NAME native_exposure_transport COMMAND test_native_exposure_transport)
    add_executable(test_native_flow_span_producer tests/test_native_flow_span_producer.cpp)
    target_include_directories(test_native_flow_span_producer PRIVATE tests)
    target_compile_options(test_native_flow_span_producer PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_native_flow_span_producer PRIVATE hexapod_practical_observation_v1)
    add_test(NAME native_flow_span_producer COMMAND test_native_flow_span_producer)
    add_executable(test_native_integrated_pipeline tests/test_native_integrated_pipeline.cpp)
    target_include_directories(test_native_integrated_pipeline PRIVATE tests)
    target_compile_options(test_native_integrated_pipeline PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_native_integrated_pipeline PRIVATE hexapod_practical_observation_v1)
    add_test(NAME native_integrated_pipeline COMMAND test_native_integrated_pipeline)
    set_tests_properties(native_integrated_pipeline PROPERTIES TIMEOUT 60)
    add_executable(test_native_range_kinematics tests/test_native_range_kinematics.cpp)
    target_include_directories(test_native_range_kinematics PRIVATE tests)
    target_compile_options(test_native_range_kinematics PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_native_range_kinematics PRIVATE hexapod_practical_observation_v1)
    add_test(NAME native_range_kinematics COMMAND test_native_range_kinematics)
    add_executable(test_native_intersample_ambiguity tests/test_native_intersample_ambiguity.cpp)
    target_include_directories(test_native_intersample_ambiguity PRIVATE tests)
    target_compile_options(test_native_intersample_ambiguity PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_native_intersample_ambiguity PRIVATE hexapod_practical_observation_v1)
    add_test(NAME native_intersample_ambiguity COMMAND test_native_intersample_ambiguity)
    add_executable(test_native_acceleration_support tests/test_native_acceleration_support.cpp)
    target_include_directories(test_native_acceleration_support PRIVATE tests)
    target_compile_options(test_native_acceleration_support PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_native_acceleration_support PRIVATE hexapod_practical_observation_v1)
    add_test(NAME native_acceleration_support COMMAND test_native_acceleration_support)
    add_executable(test_native_imu_point_kinematics tests/test_native_imu_point_kinematics.cpp)
    target_compile_options(test_native_imu_point_kinematics PRIVATE -Wall -Wextra -Werror)
    add_test(NAME native_imu_point_kinematics COMMAND test_native_imu_point_kinematics)
    add_executable(test_native_imu_point_proofs tests/test_native_imu_point_proofs.cpp)
    target_include_directories(test_native_imu_point_proofs PRIVATE tests)
    target_compile_options(test_native_imu_point_proofs PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_native_imu_point_proofs PRIVATE hexapod_practical_observation_v1)
    add_test(NAME native_imu_point_proofs COMMAND test_native_imu_point_proofs)
    add_executable(test_native_gyro_integral tests/test_native_gyro_integral.cpp)
    target_include_directories(test_native_gyro_integral PRIVATE tests)
    target_compile_options(test_native_gyro_integral PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_native_gyro_integral PRIVATE hexapod_practical_observation_v1)
    add_test(NAME native_gyro_integral COMMAND test_native_gyro_integral)
    add_executable(test_native_shared_gyro_flow tests/test_native_shared_gyro_flow.cpp)
    target_include_directories(test_native_shared_gyro_flow PRIVATE tests)
    target_compile_options(test_native_shared_gyro_flow PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_native_shared_gyro_flow PRIVATE hexapod_practical_observation_v1)
    add_test(NAME native_shared_gyro_flow COMMAND test_native_shared_gyro_flow)
    add_test(NAME native_coupled_lp_schema COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_native_coupled_lp.py --self-test-schema)
    add_test(NAME native_horizon_lp_schema COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_native_horizon_lp.py --self-test-schema)
    add_test(NAME native_position_enclosure COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_native_position_enclosure.py --self-test
        --generator $<TARGET_FILE:generate_native_gait_packets>)
    set_tests_properties(native_position_enclosure PROPERTIES TIMEOUT 120)
    add_test(NAME native_motion_enclosure COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_native_motion_enclosure.py --self-test
        --generator $<TARGET_FILE:generate_native_gait_packets>)
    set_tests_properties(native_motion_enclosure PROPERTIES TIMEOUT 120)
    add_test(NAME native_source_closure COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_native_source_closure.py --self-test
        --generator $<TARGET_FILE:generate_native_gait_packets>)
    set_tests_properties(native_source_closure PROPERTIES TIMEOUT 120)
    add_test(NAME native_reference_motion COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_native_reference_motion.py --self-test
        --generator $<TARGET_FILE:generate_native_gait_packets>)
    set_tests_properties(native_reference_motion PROPERTIES TIMEOUT 120)
    add_test(NAME native_representation_comparison COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/compare_native_representations.py --self-test)
    add_test(NAME native_rotation_graph_schema COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_native_rotation_graph.py --self-test)
    add_test(NAME native_rotation_graph_score COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/score_native_rotation_graph.py --self-test)
    add_test(NAME native_periodic_alias_proof COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_native_periodic_alias.py --self-test)
    add_test(NAME native_acquisition_observability COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_native_acquisition_observability.py --self-test)
    add_executable(test_native_force_exposure tests/test_native_force_exposure.cpp)
    target_include_directories(test_native_force_exposure PRIVATE tests)
    target_compile_options(test_native_force_exposure PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_native_force_exposure PRIVATE hexapod_practical_observation_v1)
    add_test(NAME native_force_exposure COMMAND test_native_force_exposure)
    add_executable(test_native_force_exposure_flow tests/test_native_force_exposure_flow.cpp)
    # Bind the report to the bytes actually configured for this build. An old
    # executable must not certify a subsequently edited source tree.
    file(GLOB_RECURSE E21_INPUT_HEADERS CONFIGURE_DEPENDS
        "${CMAKE_CURRENT_SOURCE_DIR}/include/observation/*.hpp")
    list(APPEND E21_INPUT_HEADERS
        "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_force_exposure_flow.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/tests/support/native_qualification_adapter.hpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/tests/support/native_qualification_forward.hpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/tools/support/native_gait_forward.hpp")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${E21_INPUT_HEADERS})
    set(E21_SOURCE_MANIFEST "{")
    foreach(E21_INPUT IN LISTS E21_INPUT_HEADERS)
        file(RELATIVE_PATH E21_RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}/.." "${E21_INPUT}")
        file(SHA256 "${E21_INPUT}" E21_SHA)
        string(APPEND E21_SOURCE_MANIFEST "\"${E21_RELATIVE}\":\"${E21_SHA}\",")
    endforeach()
    string(REGEX REPLACE ",$" "}" E21_SOURCE_MANIFEST "${E21_SOURCE_MANIFEST}")
    file(GENERATE OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/native_e21_source_manifest.hpp"
        CONTENT "#pragma once\ninline constexpr const char* native_e21_source_manifest=R\"e21(${E21_SOURCE_MANIFEST})e21\";\n")
    target_include_directories(test_native_force_exposure_flow PRIVATE tests "${CMAKE_CURRENT_BINARY_DIR}")
    target_compile_options(test_native_force_exposure_flow PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_native_force_exposure_flow PRIVATE hexapod_practical_observation_v1 nlohmann_json::nlohmann_json)
    add_test(NAME native_force_exposure_flow COMMAND test_native_force_exposure_flow)
    add_test(NAME native_force_exposure_flow_audit COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_native_force_exposure_flow.py --self-test
        --replay $<TARGET_FILE:test_native_force_exposure_flow>)
    add_executable(replay_native_changing_exposure tools/replay_native_changing_exposure.cpp)
    target_include_directories(replay_native_changing_exposure PRIVATE tests "${CMAKE_CURRENT_BINARY_DIR}")
    target_compile_options(replay_native_changing_exposure PRIVATE -Wall -Wextra -Werror -ffp-contract=off)
    target_link_libraries(replay_native_changing_exposure PRIVATE hexapod_practical_observation_v1 nlohmann_json::nlohmann_json)
    set(E22_POLICY "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-changing-exposure-development-v1.json")
    file(SHA256 "${E22_POLICY}" E22_POLICY_SHA)
    target_compile_definitions(replay_native_changing_exposure PRIVATE
        NATIVE_E22_POLICY_PATH="${E22_POLICY}" NATIVE_E22_POLICY_SHA256="${E22_POLICY_SHA}")
    file(GLOB_RECURSE E22_INPUT_HEADERS CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/include/observation/*.hpp")
    list(APPEND E22_INPUT_HEADERS "${CMAKE_CURRENT_SOURCE_DIR}/tools/replay_native_changing_exposure.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/tests/support/native_qualification_adapter.hpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/tests/support/native_qualification_forward.hpp")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${E22_INPUT_HEADERS} "${E22_POLICY}")
    set(E22_SOURCE_MANIFEST "{")
    foreach(E22_INPUT IN LISTS E22_INPUT_HEADERS)
        file(RELATIVE_PATH E22_RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}/.." "${E22_INPUT}")
        file(SHA256 "${E22_INPUT}" E22_SHA)
        string(APPEND E22_SOURCE_MANIFEST "\"${E22_RELATIVE}\":\"${E22_SHA}\",")
    endforeach()
    string(REGEX REPLACE ",$" "}" E22_SOURCE_MANIFEST "${E22_SOURCE_MANIFEST}")
    file(GENERATE OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/native_e22_source_manifest.hpp"
        CONTENT "#pragma once\ninline constexpr const char* native_e22_source_manifest=R\"e22(${E22_SOURCE_MANIFEST})e22\";\n")
    add_test(NAME native_changing_exposure COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_native_changing_exposure.py --self-test
        --replay $<TARGET_FILE:replay_native_changing_exposure>)
    set_tests_properties(native_changing_exposure PROPERTIES TIMEOUT 180)
    add_test(NAME native_gait_force_exposure_source COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_native_gait_force_exposures.py --self-test)
    add_executable(project_native_gait_force tools/project_native_gait_force.cpp)
    add_executable(export_native_contract tools/export_native_contract.cpp)
    target_include_directories(export_native_contract PRIVATE tests)
    target_compile_options(export_native_contract PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(export_native_contract PRIVATE hexapod_practical_observation_v1 nlohmann_json::nlohmann_json)
    file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/tests/support/native_qualification_adapter.hpp" NATIVE_CONTRACT_ADAPTER_HASH)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
        "${CMAKE_CURRENT_SOURCE_DIR}/tests/support/native_qualification_adapter.hpp")
    target_compile_definitions(export_native_contract PRIVATE NATIVE_CONTRACT_ADAPTER_SHA256="${NATIVE_CONTRACT_ADAPTER_HASH}")
    add_test(NAME native_contract_inventory COMMAND export_native_contract --self-test)
    add_test(NAME native_robot_feasibility_schema COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_native_robot_feasibility.py --self-test)
    add_test(NAME native_campaign_inventory_schema COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_native_campaign_inventory.py --self-test)
    add_test(NAME native_calibration_sensitivity_schema COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_native_calibration_sensitivity.py --self-test)
    add_test(NAME native_dynamics_window_schema COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_native_dynamics_window.py --self-test)
    add_test(NAME native_paired_sensor_source COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/pair_native_dynamics_packets.py --self-test)
    add_test(NAME native_paired_source_checker COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/check_native_paired_source.py --self-test)
    add_test(NAME native_paired_source_admission_rejection COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/check_native_paired_source.py --self-test
        --native-replay $<TARGET_FILE:replay_native_gait_packets>)
    add_test(NAME native_acquisition_product_schema COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_native_acquisition_products.py --self-test)
    add_test(NAME native_partition_coverage_contract COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_partition_contract.py)
    add_test(NAME native_finite_acquisition_schema COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/native_acquisition_contract.py --self-test)
    add_test(NAME native_finite_acquisition_source COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_native_finite_acquisition.py --self-test)
    add_test(NAME native_finite_acquisition_transport COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_finite_acquisition.py)
    add_test(NAME native_retained_velocity_witness_schema COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_native_retained_velocity_witness.py --self-test)
    add_executable(probe_native_angular_translation tools/probe_native_angular_translation.cpp)
    target_link_libraries(probe_native_angular_translation PRIVATE nlohmann_json::nlohmann_json)
    target_compile_options(probe_native_angular_translation PRIVATE -Wall -Wextra -Werror -ffp-contract=off)
    file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/tools/probe_native_angular_translation.cpp" NATIVE_WITNESS_SOURCE_HASH)
    file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/tools/support/native_gait_forward.hpp" NATIVE_WITNESS_FORWARD_HASH)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
        "${CMAKE_CURRENT_SOURCE_DIR}/tools/probe_native_angular_translation.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/tools/support/native_gait_forward.hpp")
    target_compile_definitions(probe_native_angular_translation PRIVATE
        NATIVE_WITNESS_SOURCE_SHA256="${NATIVE_WITNESS_SOURCE_HASH}"
        NATIVE_WITNESS_FORWARD_SHA256="${NATIVE_WITNESS_FORWARD_HASH}")
    add_test(NAME native_angular_translation_worker COMMAND probe_native_angular_translation --self-test)
    add_test(NAME native_angular_translation_search_schema COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/search_native_angular_translation.py --self-test)
    add_test(NAME native_angular_translation_independent COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_angular_translation.py)
    add_test(NAME native_historical_conditioning_contract COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_historical_conditioning.py)
    add_test(NAME native_gyro_span_closure_contract COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_gyro_span_closure.py)
    add_executable(probe_native_preacquisition_errors tools/probe_native_preacquisition_errors.cpp)
    target_link_libraries(probe_native_preacquisition_errors PRIVATE nlohmann_json::nlohmann_json)
    target_compile_options(probe_native_preacquisition_errors PRIVATE -Wall -Wextra -Werror -ffp-contract=off)
    file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/tools/probe_native_preacquisition_errors.cpp" NATIVE_PREACQUISITION_SOURCE_HASH)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
        "${CMAKE_CURRENT_SOURCE_DIR}/tools/probe_native_preacquisition_errors.cpp")
    target_compile_definitions(probe_native_preacquisition_errors PRIVATE
        NATIVE_WITNESS_SOURCE_SHA256="${NATIVE_PREACQUISITION_SOURCE_HASH}"
        NATIVE_WITNESS_FORWARD_SHA256="${NATIVE_WITNESS_FORWARD_HASH}")
    add_test(NAME native_preacquisition_errors_worker COMMAND probe_native_preacquisition_errors --self-test)
    add_test(NAME native_preacquisition_errors_contract COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_preacquisition_errors.py)
    add_test(NAME native_accepted_substeps_contract COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_accepted_substeps.py)
    add_test(NAME native_committed_mechanics_contract COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_committed_mechanics.py)
    add_test(NAME native_calibrated_history_contract COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_calibrated_history.py)
    add_test(NAME native_projected_products_contract COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_projected_products.py)
    add_test(NAME native_two_sided_force_contract COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_two_sided_force.py)
    add_test(NAME native_gyro_norms_contract COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_gyro_norms.py)
    add_test(NAME native_dependency_bounds_frame_contract COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_dependency_bounds.py)
    add_test(NAME native_shared_moments_contract COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_shared_moments.py)
    add_test(NAME native_shared_moment_conic_contract COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_shared_moment_conic.py)
    add_test(NAME native_constructed_history_contract COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_constructed_history.py)
    add_test(NAME native_ground_footprint_contract COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_ground_footprint.py)
    add_test(NAME native_whole_window_contract COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_whole_window.py)
    add_test(NAME native_shared_footprint_contract COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_shared_footprint.py)
    add_test(NAME native_cell_footprint_contract COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_cell_footprint.py)
    add_test(NAME native_component_image_rate_contract COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_component_image_rate.py)
    add_test(NAME native_coefficient_change_contract COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_coefficient_change.py)
    add_test(NAME native_signed_rotation_contract COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_signed_rotation.py)
    add_test(NAME native_bound_assignment_contract COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_bound_assignment.py)
    add_test(NAME native_force_transport_contract COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_force_transport.py)
    add_test(NAME native_exposure_closure_contract COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_exposure_closure.py)
    add_test(NAME native_constructed_velocity_contract COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_constructed_velocity.py)
    add_test(NAME native_integral_conditioning_contract COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_integral_conditioning.py)
    target_include_directories(project_native_gait_force PRIVATE tests "${CMAKE_CURRENT_BINARY_DIR}")
    target_compile_options(project_native_gait_force PRIVATE -Wall -Wextra -Werror -ffp-contract=off)
    target_link_libraries(project_native_gait_force PRIVATE hexapod_practical_observation_v1 nlohmann_json::nlohmann_json)
    set(E25_POLICY "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-gait-force-exposure-development-v1.json")
    file(SHA256 "${E25_POLICY}" E25_POLICY_SHA)
    target_compile_definitions(project_native_gait_force PRIVATE
        NATIVE_E25_POLICY_PATH="${E25_POLICY}" NATIVE_E25_POLICY_SHA256="${E25_POLICY_SHA}")
    set(E29_POLICY "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-gait-force-norm-development-v1.json")
    file(SHA256 "${E29_POLICY}" E29_POLICY_SHA)
    target_compile_definitions(project_native_gait_force PRIVATE
        NATIVE_E29_POLICY_PATH="${E29_POLICY}" NATIVE_E29_POLICY_SHA256="${E29_POLICY_SHA}")
    file(GLOB_RECURSE E25_INPUT_HEADERS CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/include/observation/*.hpp")
    list(APPEND E25_INPUT_HEADERS "${CMAKE_CURRENT_SOURCE_DIR}/tools/project_native_gait_force.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/tests/support/native_qualification_adapter.hpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/tests/support/native_qualification_forward.hpp")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${E25_INPUT_HEADERS} "${E25_POLICY}" "${E29_POLICY}")
    set(E25_SOURCE_MANIFEST "{")
    foreach(E25_INPUT IN LISTS E25_INPUT_HEADERS)
        file(RELATIVE_PATH E25_RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}/.." "${E25_INPUT}")
        file(SHA256 "${E25_INPUT}" E25_SHA)
        string(APPEND E25_SOURCE_MANIFEST "\"${E25_RELATIVE}\":\"${E25_SHA}\",")
    endforeach()
    string(REGEX REPLACE ",$" "}" E25_SOURCE_MANIFEST "${E25_SOURCE_MANIFEST}")
    file(GENERATE OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/native_e25_source_manifest.hpp"
        CONTENT "#pragma once\ninline constexpr const char* native_e25_source_manifest=R\"e25(${E25_SOURCE_MANIFEST})e25\";\n")
    add_test(NAME native_gait_force_graph_schema COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_native_gait_force_graph.py --self-test)
    add_test(NAME native_force_norm_refinement_schema COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_native_force_norm_refinement.py --self-test)
    add_test(NAME native_small_angle_lift_schema COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_native_small_angle_lift.py --self-test)
    add_test(NAME native_shared_angular_graph_schema COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_native_shared_angular_graph.py --self-test)
    add_test(NAME native_endpoint_gyro_lift_schema COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_native_endpoint_gyro_lift.py --self-test)
    add_test(NAME native_linked_gyro_graph_schema COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_native_linked_gyro_graph.py --self-test)
    add_test(NAME native_temporal_angular_graph_schema COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_native_temporal_angular_graph.py --self-test)
    add_test(NAME native_linear_bound_propagation_schema COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_native_linear_bound_propagation.py --self-test)
    add_test(NAME native_refined_angular_graph_schema COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_native_refined_angular_graph.py --self-test)
    add_test(NAME native_moment_registry_schema COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_native_moment_registry.py --self-test)
    add_test(NAME native_common_moment_graph_schema COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_native_refined_angular_graph.py --self-test --shared-moments)
    add_test(NAME native_common_temporal_moment_graph_schema COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_native_temporal_angular_graph.py --self-test --shared-moments)
    add_test(NAME native_angular_alias_schema COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_native_angular_alias.py --self-test)
    add_test(NAME native_angular_alias_certificate COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_native_angular_alias.py)
    add_test(NAME native_certificate_budget_schema COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_native_certificate_budget.py --self-test)
    add_test(NAME native_attitude_norm_schema COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_native_attitude_norm.py --self-test)
    add_executable(test_native_periodic_alias tests/test_native_periodic_alias.cpp)
    target_include_directories(test_native_periodic_alias PRIVATE tests)
    target_compile_options(test_native_periodic_alias PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_native_periodic_alias PRIVATE hexapod_practical_observation_v1)
    add_test(NAME native_periodic_alias COMMAND test_native_periodic_alias)
    add_executable(test_native_angular_alias tests/test_native_angular_alias.cpp)
    target_include_directories(test_native_angular_alias PRIVATE tests)
    target_compile_options(test_native_angular_alias PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_native_angular_alias PRIVATE hexapod_practical_observation_v1)
    add_test(NAME native_angular_alias COMMAND test_native_angular_alias)
    add_executable(test_native_rotation_graph tests/test_native_rotation_graph.cpp)
    target_include_directories(test_native_rotation_graph PRIVATE tests)
    target_compile_options(test_native_rotation_graph PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_native_rotation_graph PRIVATE hexapod_practical_observation_v1 nlohmann_json::nlohmann_json)
    add_test(NAME native_rotation_graph COMMAND test_native_rotation_graph)
    add_test(NAME native_knot_consistency COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_native_knot_consistency.py --self-test)
    add_test(NAME native_source_declaration_score COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/score_native_source_declaration.py --self-test)
    add_executable(test_native_geometry_counterfactual tests/test_native_geometry_counterfactual.cpp)
    target_include_directories(test_native_geometry_counterfactual PRIVATE tests)
    target_compile_options(test_native_geometry_counterfactual PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_native_geometry_counterfactual PRIVATE hexapod_practical_observation_v1)
    add_test(NAME native_geometry_counterfactual COMMAND test_native_geometry_counterfactual)
    add_executable(replay_native_gait_packets tools/replay_native_gait_packets.cpp)
    target_include_directories(replay_native_gait_packets PRIVATE tests)
    target_compile_options(replay_native_gait_packets PRIVATE -Wall -Wextra -Werror)
    file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-rotation-graph-development-v1.json" NATIVE_ROTATION_GRAPH_POLICY_HASH)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-rotation-graph-development-v1.json")
    target_compile_definitions(replay_native_gait_packets PRIVATE
        NATIVE_ROTATION_GRAPH_POLICY_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-rotation-graph-development-v1.json"
        NATIVE_ROTATION_GRAPH_POLICY_SHA256="${NATIVE_ROTATION_GRAPH_POLICY_HASH}")
    file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-source-closure-development-v1.json" NATIVE_SOURCE_CLOSURE_POLICY_HASH)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-source-closure-development-v1.json")
    target_compile_definitions(replay_native_gait_packets PRIVATE
        NATIVE_SOURCE_CLOSURE_POLICY_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-source-closure-development-v1.json"
        NATIVE_SOURCE_CLOSURE_POLICY_SHA256="${NATIVE_SOURCE_CLOSURE_POLICY_HASH}")
    file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-source-composed-development-v1.json" NATIVE_SOURCE_COMPOSED_POLICY_HASH)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-source-composed-development-v1.json")
    target_compile_definitions(replay_native_gait_packets PRIVATE
        NATIVE_SOURCE_COMPOSED_POLICY_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-source-composed-development-v1.json"
        NATIVE_SOURCE_COMPOSED_POLICY_SHA256="${NATIVE_SOURCE_COMPOSED_POLICY_HASH}")
    file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-reference-motion-development-v1.json" NATIVE_REFERENCE_MOTION_POLICY_HASH)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-reference-motion-development-v1.json")
    target_compile_definitions(replay_native_gait_packets PRIVATE
        NATIVE_REFERENCE_MOTION_POLICY_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-reference-motion-development-v1.json"
        NATIVE_REFERENCE_MOTION_POLICY_SHA256="${NATIVE_REFERENCE_MOTION_POLICY_HASH}")
    file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-gait-observer-development-v1.json" NATIVE_GAIT_POLICY_HASH)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-gait-observer-development-v1.json")
    target_compile_definitions(replay_native_gait_packets PRIVATE
        NATIVE_GAIT_DEVELOPMENT_POLICY_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-gait-observer-development-v1.json"
        NATIVE_GAIT_DEVELOPMENT_POLICY_SHA256="${NATIVE_GAIT_POLICY_HASH}")
    file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-gait-observer-development-v2.json" NATIVE_GAIT_FAST_POLICY_HASH)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-gait-observer-development-v2.json")
    target_compile_definitions(replay_native_gait_packets PRIVATE
        NATIVE_GAIT_FAST_DEVELOPMENT_POLICY_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-gait-observer-development-v2.json"
        NATIVE_GAIT_FAST_DEVELOPMENT_POLICY_SHA256="${NATIVE_GAIT_FAST_POLICY_HASH}")
    file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-integrated-gait-development-v1.json" NATIVE_INTEGRATED_POLICY_HASH)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-integrated-gait-development-v1.json")
    target_compile_definitions(replay_native_gait_packets PRIVATE
        NATIVE_INTEGRATED_DEVELOPMENT_POLICY_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-integrated-gait-development-v1.json"
        NATIVE_INTEGRATED_DEVELOPMENT_POLICY_SHA256="${NATIVE_INTEGRATED_POLICY_HASH}")
    file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-integrated-gait-development-v2.json" NATIVE_CONSTRAINED_POLICY_HASH)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-integrated-gait-development-v2.json")
    target_compile_definitions(replay_native_gait_packets PRIVATE
        NATIVE_CONSTRAINED_DEVELOPMENT_POLICY_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-integrated-gait-development-v2.json"
        NATIVE_CONSTRAINED_DEVELOPMENT_POLICY_SHA256="${NATIVE_CONSTRAINED_POLICY_HASH}")
    file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-integrated-gait-development-v3.json" NATIVE_CONTRACTED_POLICY_HASH)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-integrated-gait-development-v3.json")
    target_compile_definitions(replay_native_gait_packets PRIVATE
        NATIVE_CONTRACTED_DEVELOPMENT_POLICY_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-integrated-gait-development-v3.json"
        NATIVE_CONTRACTED_DEVELOPMENT_POLICY_SHA256="${NATIVE_CONTRACTED_POLICY_HASH}")
    file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-integrated-gait-development-v4.json" NATIVE_LOCAL_POLICY_HASH)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-integrated-gait-development-v4.json")
    target_compile_definitions(replay_native_gait_packets PRIVATE
        NATIVE_LOCAL_DEVELOPMENT_POLICY_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-integrated-gait-development-v4.json"
        NATIVE_LOCAL_DEVELOPMENT_POLICY_SHA256="${NATIVE_LOCAL_POLICY_HASH}")
    file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-integrated-gait-development-v5.json" NATIVE_IMU_POINT_POLICY_HASH)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-integrated-gait-development-v5.json")
    target_compile_definitions(replay_native_gait_packets PRIVATE
        NATIVE_IMU_POINT_POLICY_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-integrated-gait-development-v5.json"
        NATIVE_IMU_POINT_POLICY_SHA256="${NATIVE_IMU_POINT_POLICY_HASH}")
    file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-integrated-gait-development-v6.json" NATIVE_IMU_RECENTERED_POLICY_HASH)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-integrated-gait-development-v6.json")
    target_compile_definitions(replay_native_gait_packets PRIVATE
        NATIVE_IMU_RECENTERED_POLICY_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-integrated-gait-development-v6.json"
        NATIVE_IMU_RECENTERED_POLICY_SHA256="${NATIVE_IMU_RECENTERED_POLICY_HASH}")
    file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-integrated-gait-development-v7.json" NATIVE_SHARED_GYRO_POLICY_HASH)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-integrated-gait-development-v7.json")
    target_compile_definitions(replay_native_gait_packets PRIVATE
        NATIVE_SHARED_GYRO_POLICY_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-integrated-gait-development-v7.json"
        NATIVE_SHARED_GYRO_POLICY_SHA256="${NATIVE_SHARED_GYRO_POLICY_HASH}")
    file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-integrated-gait-development-v8.json" NATIVE_SHARED_HEIGHT_POLICY_HASH)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-integrated-gait-development-v8.json")
    target_compile_definitions(replay_native_gait_packets PRIVATE
        NATIVE_SHARED_HEIGHT_POLICY_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-integrated-gait-development-v8.json"
        NATIVE_SHARED_HEIGHT_POLICY_SHA256="${NATIVE_SHARED_HEIGHT_POLICY_HASH}")
    file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-integrated-gait-development-v9.json" NATIVE_COUPLED_MOTION_POLICY_HASH)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-integrated-gait-development-v9.json")
    target_compile_definitions(replay_native_gait_packets PRIVATE
        NATIVE_COUPLED_MOTION_POLICY_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-integrated-gait-development-v9.json"
        NATIVE_COUPLED_MOTION_POLICY_SHA256="${NATIVE_COUPLED_MOTION_POLICY_HASH}")
    file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-integrated-gait-development-v10.json" NATIVE_COUPLED_IMPULSE_POLICY_HASH)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-integrated-gait-development-v10.json")
    target_compile_definitions(replay_native_gait_packets PRIVATE
        NATIVE_COUPLED_IMPULSE_POLICY_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-integrated-gait-development-v10.json"
        NATIVE_COUPLED_IMPULSE_POLICY_SHA256="${NATIVE_COUPLED_IMPULSE_POLICY_HASH}")
    file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-flow-budget-development-v1.json" NATIVE_FLOW_BUDGET_POLICY_HASH)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-flow-budget-development-v1.json")
    target_compile_definitions(replay_native_gait_packets PRIVATE
        NATIVE_FLOW_BUDGET_POLICY_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-flow-budget-development-v1.json"
        NATIVE_FLOW_BUDGET_POLICY_SHA256="${NATIVE_FLOW_BUDGET_POLICY_HASH}")
    file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-gait-replay-scheduling-development-v1.json" NATIVE_REPLAY_SCHEDULE_HASH)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-gait-replay-scheduling-development-v1.json")
    target_compile_definitions(replay_native_gait_packets PRIVATE
        NATIVE_REPLAY_SCHEDULE_POLICY_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-gait-replay-scheduling-development-v1.json"
        NATIVE_REPLAY_SCHEDULE_POLICY_SHA256="${NATIVE_REPLAY_SCHEDULE_HASH}")
    target_link_libraries(replay_native_gait_packets PRIVATE hexapod_practical_observation_v1 nlohmann_json::nlohmann_json OpenSSL::Crypto)
    file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-geometry-counterfactual-development-v1.json" NATIVE_GEOMETRY_COUNTERFACTUAL_HASH)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-geometry-counterfactual-development-v1.json")
    target_compile_definitions(replay_native_gait_packets PRIVATE
        NATIVE_GEOMETRY_COUNTERFACTUAL_POLICY_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/native-geometry-counterfactual-development-v1.json"
        NATIVE_GEOMETRY_COUNTERFACTUAL_POLICY_SHA256="${NATIVE_GEOMETRY_COUNTERFACTUAL_HASH}")
    add_test(NAME native_gait_observer_development_contract COMMAND replay_native_gait_packets --self-test)
    add_test(NAME native_gait_rate_contract COMMAND replay_native_gait_packets --self-test-rate-contract)
    endif()
    add_executable(test_native_set_control_runtime tests/test_native_set_control_runtime.cpp)
    target_include_directories(test_native_set_control_runtime PRIVATE tests)
    target_compile_options(test_native_set_control_runtime PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_native_set_control_runtime PRIVATE hexapod_server_core hexapod_practical_observation_v1)
    add_test(NAME native_set_control_runtime COMMAND test_native_set_control_runtime)
    set_tests_properties(native_set_control_runtime PROPERTIES TIMEOUT 30)
    target_include_directories(test_native_set_observation PRIVATE ../hexapod-common/include)
    target_compile_features(test_native_set_observation PRIVATE cxx_std_20)
    target_compile_options(test_native_set_observation PRIVATE -Wall -Wextra -Werror)
    add_test(NAME native_set_observation COMMAND test_native_set_observation)
    add_executable(test_native_bounded_lag_observation tests/test_native_bounded_lag_observation.cpp)
    target_include_directories(test_native_bounded_lag_observation PRIVATE tests include ../hexapod-common/include)
    target_compile_features(test_native_bounded_lag_observation PRIVATE cxx_std_20)
    target_compile_options(test_native_bounded_lag_observation PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_native_bounded_lag_observation PRIVATE hexapod_practical_observation_v1 Threads::Threads)
    add_test(NAME native_bounded_lag_observation COMMAND test_native_bounded_lag_observation)
    set_tests_properties(native_bounded_lag_observation PROPERTIES TIMEOUT 15)
    add_executable(audit_native_bridge_inputs tools/audit_native_bridge_inputs.cpp
        ../hexapod-pi-bridge/src/yahboom_observation.cpp ../hexapod-pi-bridge/src/mtf02p_observation.cpp)
    target_include_directories(audit_native_bridge_inputs PRIVATE include ../hexapod-common/include ../hexapod-pi-bridge/include)
    target_compile_features(audit_native_bridge_inputs PRIVATE cxx_std_20)
    target_compile_options(audit_native_bridge_inputs PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(audit_native_bridge_inputs PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME native_bridge_input_capabilities COMMAND audit_native_bridge_inputs --emit-json)
    add_test(NAME native_point_integral_envelope COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_point_integral_envelope.py)
    add_executable(replay_native_point_delayed tools/replay_native_point_delayed.cpp)
    target_include_directories(replay_native_point_delayed PRIVATE tests tools)
    target_link_libraries(replay_native_point_delayed PRIVATE hexapod_practical_observation_v1 nlohmann_json::nlohmann_json OpenSSL::Crypto)
    target_compile_options(replay_native_point_delayed PRIVATE -Wall -Wextra -Werror -ffp-contract=off)
    add_test(NAME native_point_delayed_endpoint COMMAND replay_native_point_delayed --self-test)
    add_test(NAME native_point_delayed_contract COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_point_delayed.py)
    add_test(NAME native_point_alias_contract COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_point_alias.py)
    add_test(NAME practical_probabilistic_contract COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_practical_probabilistic_contract.py)
    set_tests_properties(practical_probabilistic_contract PROPERTIES TIMEOUT 15)
    add_test(NAME practical_probabilistic_replay_score COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_practical_probabilistic_replay_score.py)
    set_tests_properties(practical_probabilistic_replay_score PROPERTIES TIMEOUT 15)
    add_test(NAME practical_probabilistic_trial COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_practical_probabilistic_trial.py)
    set_tests_properties(practical_probabilistic_trial PROPERTIES TIMEOUT 45)
    add_executable(replay_practical_probabilistic_filter tools/replay_practical_probabilistic_filter.cpp)
    target_include_directories(replay_practical_probabilistic_filter PRIVATE tools include)
    target_link_libraries(replay_practical_probabilistic_filter PRIVATE nlohmann_json::nlohmann_json)
    target_compile_features(replay_practical_probabilistic_filter PRIVATE cxx_std_20)
    target_compile_options(replay_practical_probabilistic_filter PRIVATE -Wall -Wextra -Werror -O2)
    add_executable(test_practical_probabilistic_filter tests/test_practical_probabilistic_filter.cpp)
    target_include_directories(test_practical_probabilistic_filter PRIVATE tools include)
    target_compile_features(test_practical_probabilistic_filter PRIVATE cxx_std_20)
    target_compile_options(test_practical_probabilistic_filter PRIVATE -Wall -Wextra -Werror -O2)
    add_test(NAME practical_probabilistic_filter COMMAND test_practical_probabilistic_filter)
    set_tests_properties(practical_probabilistic_filter PROPERTIES TIMEOUT 15)
    add_test(NAME practical_probabilistic_development COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_practical_probabilistic_development.py
        $<TARGET_FILE:replay_practical_probabilistic_filter>)
    set_tests_properties(practical_probabilistic_development PROPERTIES TIMEOUT 45)
    add_executable(replay_practical_probabilistic_exposure tools/replay_practical_probabilistic_exposure.cpp)
    target_include_directories(replay_practical_probabilistic_exposure PRIVATE include)
    target_link_libraries(replay_practical_probabilistic_exposure PRIVATE nlohmann_json::nlohmann_json)
    target_compile_features(replay_practical_probabilistic_exposure PRIVATE cxx_std_20)
    target_compile_options(replay_practical_probabilistic_exposure PRIVATE -Wall -Wextra -Werror -O2)
    add_test(NAME practical_probabilistic_comparison COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_practical_probabilistic_comparison.py
        $<TARGET_FILE:replay_practical_probabilistic_filter> $<TARGET_FILE:replay_practical_probabilistic_exposure>)
    set_tests_properties(practical_probabilistic_comparison PROPERTIES TIMEOUT 60)
    add_test(NAME practical_probabilistic_faults COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_practical_probabilistic_faults.py
        $<TARGET_FILE:replay_practical_probabilistic_filter>)
    set_tests_properties(practical_probabilistic_faults PROPERTIES TIMEOUT 120)
    add_executable(test_practical_probabilistic_geometry tests/test_practical_probabilistic_geometry.cpp)
    target_include_directories(test_practical_probabilistic_geometry PRIVATE tools include)
    target_compile_features(test_practical_probabilistic_geometry PRIVATE cxx_std_20)
    target_compile_options(test_practical_probabilistic_geometry PRIVATE -Wall -Wextra -Werror -O2)
    add_test(NAME practical_probabilistic_geometry COMMAND test_practical_probabilistic_geometry)
    set_tests_properties(practical_probabilistic_geometry PROPERTIES TIMEOUT 15)
    add_test(NAME practical_probabilistic_envelope COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_practical_probabilistic_envelope.py)
    set_tests_properties(practical_probabilistic_envelope PROPERTIES TIMEOUT 60)
    add_executable(test_practical_probabilistic_worker tests/test_practical_probabilistic_worker.cpp)
    add_executable(test_probabilistic_observer tests/test_probabilistic_observer.cpp
        ../hexapod-opengl-visualiser/src/parsing/json_extract.cpp)
    target_include_directories(test_probabilistic_observer PRIVATE ../hexapod-opengl-visualiser/include)
    target_compile_options(test_probabilistic_observer PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_probabilistic_observer PRIVATE hexapod_server_core nlohmann_json::nlohmann_json Threads::Threads)
    add_test(NAME probabilistic_observer COMMAND test_probabilistic_observer)
    set_tests_properties(probabilistic_observer PROPERTIES TIMEOUT 15)
    add_executable(test_practical_interval_integration tests/test_practical_interval_integration.cpp
        ../hexapod-opengl-visualiser/src/parsing/json_extract.cpp)
    target_include_directories(test_practical_interval_integration PRIVATE tools ../hexapod-opengl-visualiser/include)
    target_compile_options(test_practical_interval_integration PRIVATE -Wall -Wextra -Werror -O2)
    target_link_libraries(test_practical_interval_integration PRIVATE hexapod_server_core nlohmann_json::nlohmann_json Threads::Threads)
    add_test(NAME practical_interval_integration COMMAND test_practical_interval_integration)
    set_tests_properties(practical_interval_integration PROPERTIES TIMEOUT 20)
    add_executable(test_physics_interval_source tests/test_physics_interval_source.cpp)
    target_link_libraries(test_physics_interval_source PRIVATE hexapod_server_core hexapod_test_support nlohmann_json::nlohmann_json)
    target_compile_options(test_physics_interval_source PRIVATE -Wall -Wextra -Werror -O2)
    # Separate TEST-LOCAL completed-state feedback permission. Never enables the
    # production point consumer or a native source's control capability.
    set(NATIVE_INTERVAL_PROBE_PINNED 1)
    function(native_interval_probe_pin relative expected)
        set(path "${CMAKE_CURRENT_SOURCE_DIR}/${relative}")
        set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${path}")
        if(EXISTS "${path}")
            file(SHA256 "${path}" actual)
        else()
            set(actual missing)
        endif()
        if(NOT actual STREQUAL expected)
            set(NATIVE_INTERVAL_PROBE_PINNED 0 PARENT_SCOPE)
        endif()
    endfunction()
    native_interval_probe_pin(../docs/testing-baselines/hardware/practical-native-conditional-200-result-2026-11-05.json 0e9627556c4caa1553e2f1a5ddf531492b70a6eea6f1fa607cf438772fb36d15)
    native_interval_probe_pin(tools/support/practical_interval_imu.hpp 601a0943f3d7f29f80f8edb4fb36a1cfc49dfb9d34b896aa16381f359faf6d63)
    native_interval_probe_pin(tools/support/practical_probabilistic_filter.hpp b831fc515a06a3c12860c595e68210f7bd810abeb372067f8c681127766d637c)
    native_interval_probe_pin(tools/support/practical_probabilistic_tilt.hpp 471950ef2dbc3eafe85020bebdb25d04d106edc05b650f3660ff0cfb103cefae)
    native_interval_probe_pin(tests/support/native_acquisition_noise_probe.hpp 16d10cf42fbef2ccab9d997fe1a9937114294251c10acd82850f71eb7a6d2292)
    native_interval_probe_pin(tools/native_interval_noise_inputs.cpp 0aad15cb9ae24bc36642acbdecf25322d45e2d4d4ca98ded01691a521b463f86)
    native_interval_probe_pin(tools/native_interval_replay_campaign.py 06a2cec8ace72dd373a251400ffad742733cc00705b27222cf46035fb9cd64f6)
    target_compile_definitions(test_physics_interval_source PRIVATE NATIVE_INTERVAL_PROBE_PINNED=${NATIVE_INTERVAL_PROBE_PINNED})
    add_executable(test_native_completed_equivalence tests/test_native_completed_equivalence.cpp)
    target_compile_options(test_native_completed_equivalence PRIVATE -Wall -Wextra -Werror -O2)
    target_compile_definitions(test_native_completed_equivalence PRIVATE NATIVE_INTERVAL_PROBE_PINNED=${NATIVE_INTERVAL_PROBE_PINNED})
    target_link_libraries(test_native_completed_equivalence PRIVATE hexapod_server_core)
    add_test(NAME native_completed_equivalence COMMAND test_native_completed_equivalence)
    set_tests_properties(native_completed_equivalence PROPERTIES TIMEOUT 30)
    add_test(NAME physics_interval_source COMMAND test_physics_interval_source)
    set_tests_properties(physics_interval_source PROPERTIES TIMEOUT 15)
    add_test(NAME native_motion_audit COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_motion_audit.py)
    add_test(NAME native_promotion_contract COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_promotion_screen.py $<TARGET_FILE:test_physics_interval_source>)
    add_test(NAME native_promotion_audit COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_promotion_audit.py)
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-physics-sim/build/hexapod-physics-sim")
        foreach(direction IN ITEMS turn turn_reverse)
            add_test(NAME physics_native_interval_feedback_${direction}
                COMMAND test_physics_interval_source --physics-feedback-turn-screen
                    "${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-physics-sim/build/hexapod-physics-sim" ${direction})
            set_tests_properties(physics_native_interval_feedback_${direction}
                PROPERTIES TIMEOUT 60 SKIP_RETURN_CODE 77 LABELS "physics;native-feedback-development")
            add_test(NAME physics_native_interval_pi_${direction}
                COMMAND test_physics_interval_source --physics-feedback-turn-screen
                    "${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-physics-sim/build/hexapod-physics-sim" ${direction})
            set_tests_properties(physics_native_interval_pi_${direction} PROPERTIES
                TIMEOUT 60 SKIP_RETURN_CODE 77 LABELS "physics;native-feedback-development"
                ENVIRONMENT "HEXAPOD_NATIVE_MOTION_PI_SCREEN=1;HEXAPOD_NATIVE_VELOCITY_ERROR_SCREEN=0;HEXAPOD_EXACT_STANCE_END_SCREEN=1")
        endforeach()
        add_test(NAME physics_native_interval_velocity_feedback_wave
            COMMAND test_physics_interval_source --physics-feedback-translation-screen
                "${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-physics-sim/build/hexapod-physics-sim" wave)
        set_tests_properties(physics_native_interval_velocity_feedback_wave PROPERTIES
            TIMEOUT 60 SKIP_RETURN_CODE 77 LABELS "physics;native-feedback-development"
            ENVIRONMENT "HEXAPOD_NATIVE_VELOCITY_ERROR_SCREEN=1")
        foreach(motion IN ITEMS wave transitions curve)
            add_test(NAME physics_native_interval_pi_${motion}
                COMMAND test_physics_interval_source --physics-feedback-pi-screen
                    "${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-physics-sim/build/hexapod-physics-sim" ${motion})
            set_tests_properties(physics_native_interval_pi_${motion} PROPERTIES
                TIMEOUT 60 SKIP_RETURN_CODE 77 LABELS "physics;native-feedback-development"
                ENVIRONMENT "HEXAPOD_NATIVE_MOTION_PI_SCREEN=1;HEXAPOD_NATIVE_VELOCITY_ERROR_SCREEN=0;HEXAPOD_EXACT_STANCE_END_SCREEN=1")
        endforeach()
        foreach(motion IN ITEMS turn turn_reverse wave curve transitions)
            if(motion STREQUAL transitions)
                set(foot_screen --physics-feedback-transition-translation-screen)
            elseif(motion MATCHES "^turn")
                set(foot_screen --physics-feedback-turn-screen)
            else()
                set(foot_screen --physics-feedback-pi-screen)
            endif()
            add_test(NAME physics_native_interval_foot_${motion}
                COMMAND test_physics_interval_source ${foot_screen}
                    "${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-physics-sim/build/hexapod-physics-sim" ${motion})
            set_tests_properties(physics_native_interval_foot_${motion} PROPERTIES
                TIMEOUT 60 SKIP_RETURN_CODE 77 LABELS "physics;native-feedback-development"
                ENVIRONMENT "HEXAPOD_NATIVE_MOTION_PI_SCREEN=1;HEXAPOD_NATIVE_VELOCITY_ERROR_SCREEN=0;HEXAPOD_EXACT_STANCE_END_SCREEN=1;HEXAPOD_NATIVE_FOOT_TRACKING_SCREEN=1;HEXAPOD_NATIVE_YAW_NORMALIZATION_SCREEN=0")
        endforeach()
        foreach(motion IN ITEMS turn turn_reverse wave curve transitions transitions_yaw_reverse)
            if(motion MATCHES "^transitions")
                set(yaw_units_screen --physics-feedback-transition-screen)
            elseif(motion MATCHES "^turn")
                set(yaw_units_screen --physics-feedback-turn-screen)
            else()
                set(yaw_units_screen --physics-feedback-pi-screen)
            endif()
            add_test(NAME physics_native_interval_yaw_units_${motion}
                COMMAND test_physics_interval_source ${yaw_units_screen}
                    "${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-physics-sim/build/hexapod-physics-sim" ${motion})
            set_tests_properties(physics_native_interval_yaw_units_${motion} PROPERTIES
                TIMEOUT 60 SKIP_RETURN_CODE 77 LABELS "physics;native-feedback-development"
                ENVIRONMENT "HEXAPOD_NATIVE_MOTION_PI_SCREEN=1;HEXAPOD_NATIVE_VELOCITY_ERROR_SCREEN=0;HEXAPOD_EXACT_STANCE_END_SCREEN=1;HEXAPOD_NATIVE_FOOT_TRACKING_SCREEN=1;HEXAPOD_NATIVE_YAW_NORMALIZATION_SCREEN=1")
        endforeach()
    endif()
    add_executable(test_probabilistic_control tests/test_probabilistic_control.cpp)
    target_compile_options(test_probabilistic_control PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_probabilistic_control PRIVATE hexapod_server_core nlohmann_json::nlohmann_json)
    add_test(NAME probabilistic_control COMMAND test_probabilistic_control)
    set_tests_properties(probabilistic_control PROPERTIES TIMEOUT 15)
    add_executable(test_probabilistic_replay_source tests/test_probabilistic_replay_source.cpp)
    target_link_libraries(test_probabilistic_replay_source PRIVATE hexapod_server_core nlohmann_json::nlohmann_json)
    target_compile_options(test_probabilistic_replay_source PRIVATE -Wall -Wextra -Werror)
    add_test(NAME probabilistic_replay_launch COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_probabilistic_replay_launch.py
        $<TARGET_FILE:hexapod-server> $<TARGET_FILE:test_probabilistic_replay_source>)
    set_tests_properties(probabilistic_replay_launch PROPERTIES TIMEOUT 30)
    add_test(NAME practical_interval_launch COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_practical_interval_launch.py
        $<TARGET_FILE:hexapod-server> $<TARGET_FILE:test_probabilistic_replay_source>)
    set_tests_properties(practical_interval_launch PROPERTIES TIMEOUT 30)
    add_test(NAME practical_interval_qualification_contract COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_practical_interval_qualification.py)
    set_tests_properties(practical_interval_qualification_contract PROPERTIES TIMEOUT 45)
    add_test(NAME practical_interval_height_audit COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_practical_interval_height_audit.py)
    set_tests_properties(practical_interval_height_audit PROPERTIES TIMEOUT 10)
    add_test(NAME practical_interval_height_confirmation_contract COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_practical_interval_height_confirmation.py)
    set_tests_properties(practical_interval_height_confirmation_contract PROPERTIES TIMEOUT 15)
    target_include_directories(test_practical_probabilistic_worker PRIVATE tools include)
    target_compile_features(test_practical_probabilistic_worker PRIVATE cxx_std_20)
    target_compile_options(test_practical_probabilistic_worker PRIVATE -Wall -Wextra -Werror -O2)
    target_link_libraries(test_practical_probabilistic_worker PRIVATE Threads::Threads)
    add_test(NAME practical_probabilistic_worker COMMAND test_practical_probabilistic_worker)
    set_tests_properties(practical_probabilistic_worker PROPERTIES TIMEOUT 20)
    add_executable(bench_practical_probabilistic_worker tools/bench_practical_probabilistic_worker.cpp)
    target_include_directories(bench_practical_probabilistic_worker PRIVATE tools include)
    target_compile_features(bench_practical_probabilistic_worker PRIVATE cxx_std_20)
    target_compile_options(bench_practical_probabilistic_worker PRIVATE -Wall -Wextra -Werror -O2)
    target_link_libraries(bench_practical_probabilistic_worker PRIVATE Threads::Threads nlohmann_json::nlohmann_json)
    add_test(NAME practical_probabilistic_worker_bench COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_practical_probabilistic_worker_bench.py
        $<TARGET_FILE:bench_practical_probabilistic_worker>)
    set_tests_properties(practical_probabilistic_worker_bench PROPERTIES TIMEOUT 15)
    add_test(NAME practical_probabilistic_qualification COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_practical_probabilistic_qualification.py)
    set_tests_properties(practical_probabilistic_qualification PROPERTIES TIMEOUT 60)
    add_executable(test_practical_probabilistic_tilt tests/test_practical_probabilistic_tilt.cpp)
    target_include_directories(test_practical_probabilistic_tilt PRIVATE tools include)
    target_compile_features(test_practical_probabilistic_tilt PRIVATE cxx_std_20)
    target_compile_options(test_practical_probabilistic_tilt PRIVATE -Wall -Wextra -Werror -O2)
    add_test(NAME practical_probabilistic_tilt COMMAND test_practical_probabilistic_tilt)
    set_tests_properties(practical_probabilistic_tilt PROPERTIES TIMEOUT 15)
    add_executable(test_practical_interval_imu tests/test_practical_interval_imu.cpp)
    target_include_directories(test_practical_interval_imu PRIVATE tools include)
    target_compile_features(test_practical_interval_imu PRIVATE cxx_std_20)
    target_compile_options(test_practical_interval_imu PRIVATE -Wall -Wextra -Werror -O2)
    add_test(NAME practical_interval_imu COMMAND test_practical_interval_imu)
    set_tests_properties(practical_interval_imu PROPERTIES TIMEOUT 20)
    add_executable(replay_practical_interval_imu tools/replay_practical_interval_imu.cpp)
    add_executable(native_interval_noise_inputs tools/native_interval_noise_inputs.cpp)
    target_include_directories(native_interval_noise_inputs PRIVATE tools include ../hexapod-common/include)
    target_compile_features(native_interval_noise_inputs PRIVATE cxx_std_20)
    target_compile_options(native_interval_noise_inputs PRIVATE -Wall -Wextra -Werror -O2)
    target_link_libraries(native_interval_noise_inputs PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME native_interval_replay_contract COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_interval_replay_campaign.py $<TARGET_FILE:native_interval_noise_inputs>)
    set_tests_properties(native_interval_replay_contract PROPERTIES TIMEOUT 15)
    target_include_directories(replay_practical_interval_imu PRIVATE tools include)
    target_compile_features(replay_practical_interval_imu PRIVATE cxx_std_20)
    target_compile_options(replay_practical_interval_imu PRIVATE -Wall -Wextra -Werror -O2)
    target_link_libraries(replay_practical_interval_imu PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME practical_interval_study COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_practical_interval_study.py $<TARGET_FILE:replay_practical_interval_imu>)
    set_tests_properties(practical_interval_study PROPERTIES TIMEOUT 30)
    add_test(NAME practical_probabilistic_tilt_design COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_practical_probabilistic_tilt_design.py)
    set_tests_properties(practical_probabilistic_tilt_design PROPERTIES TIMEOUT 15)
    add_test(NAME practical_probabilistic_tilt_profile COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_practical_probabilistic_tilt_profile.py)
    set_tests_properties(practical_probabilistic_tilt_profile PROPERTIES TIMEOUT 60)
    add_test(NAME practical_probabilistic_modular_scope COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_practical_probabilistic_modular_scope.py)
    set_tests_properties(practical_probabilistic_modular_scope PROPERTIES TIMEOUT 15)
    add_executable(test_native_set_observation_json tests/test_native_set_observation_json.cpp)
    target_include_directories(test_native_set_observation_json PRIVATE ../hexapod-common/include)
    target_compile_features(test_native_set_observation_json PRIVATE cxx_std_20)
    target_compile_options(test_native_set_observation_json PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_native_set_observation_json PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME native_set_observation_json COMMAND test_native_set_observation_json)
    add_executable(test_native_set_observation_preview tests/test_native_set_observation_preview.cpp)
    target_include_directories(test_native_set_observation_preview PRIVATE tests)
    target_compile_options(test_native_set_observation_preview PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_native_set_observation_preview PRIVATE hexapod_practical_observation_v1 nlohmann_json::nlohmann_json Threads::Threads)
    add_test(NAME native_set_observation_preview COMMAND test_native_set_observation_preview)
    set_tests_properties(native_set_observation_preview PROPERTIES TIMEOUT 30)
    add_executable(test_native_set_observation_telemetry tests/test_native_set_observation_telemetry.cpp
        ../hexapod-opengl-visualiser/src/parsing/native_set_observation.cpp)
    target_include_directories(test_native_set_observation_telemetry PRIVATE tests ../hexapod-opengl-visualiser/include)
    target_compile_options(test_native_set_observation_telemetry PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_native_set_observation_telemetry PRIVATE hexapod_server_core nlohmann_json::nlohmann_json Threads::Threads)
    add_test(NAME native_set_observation_telemetry COMMAND test_native_set_observation_telemetry)
    set_tests_properties(native_set_observation_telemetry PROPERTIES TIMEOUT 30)
    add_executable(test_practical_native_development tests/test_practical_native_development.cpp)
    add_executable(test_native_qualification_forward tests/test_native_qualification_forward.cpp)
    target_include_directories(test_native_qualification_forward PRIVATE tests)
    target_compile_features(test_native_qualification_forward PRIVATE cxx_std_20)
    target_compile_options(test_native_qualification_forward PRIVATE -Wall -Wextra -Werror)
    add_test(NAME native_qualification_forward COMMAND test_native_qualification_forward)
    add_executable(bench_native_continuous_qualification tools/bench_native_continuous_qualification.cpp)
    target_include_directories(bench_native_continuous_qualification PRIVATE tests)
    target_compile_options(bench_native_continuous_qualification PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(bench_native_continuous_qualification PRIVATE hexapod_practical_observation_v1 Threads::Threads)
    # Explicit diagnostic campaign, not a replacement for frozen evaluation.
    add_executable(bench_native_qualification_boundaries tools/bench_native_qualification_boundaries.cpp)
    target_include_directories(bench_native_qualification_boundaries PRIVATE tests)
    target_compile_options(bench_native_qualification_boundaries PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(bench_native_qualification_boundaries PRIVATE hexapod_practical_observation_v1 Threads::Threads)
    add_test(NAME native_continuous_scorer COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_continuous_scorer.py $<TARGET_FILE:bench_native_continuous_qualification>)
    set_tests_properties(native_continuous_scorer PROPERTIES TIMEOUT 120)
    add_executable(test_native_qualification_arrivals tests/test_native_qualification_arrivals.cpp)
    target_include_directories(test_native_qualification_arrivals PRIVATE tests)
    target_compile_options(test_native_qualification_arrivals PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_native_qualification_arrivals PRIVATE hexapod_practical_observation_v1 Threads::Threads)
    add_test(NAME native_qualification_arrivals COMMAND test_native_qualification_arrivals)
    add_executable(bench_native_worker_delivery tools/bench_native_worker_delivery.cpp)
    target_include_directories(bench_native_worker_delivery PRIVATE tests)
    target_compile_options(bench_native_worker_delivery PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(bench_native_worker_delivery PRIVATE hexapod_practical_observation_v1 Threads::Threads)
    add_test(NAME native_worker_delivery COMMAND bench_native_worker_delivery --self-test)
    set_tests_properties(native_worker_delivery PROPERTIES TIMEOUT 20)
    add_test(NAME native_qualification_manifest COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_qualification_manifest.py)
    add_test(NAME native_qualification_audit COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_qualification_audit.py)
    target_include_directories(test_practical_native_development PRIVATE tests)
    target_compile_options(test_practical_native_development PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_practical_native_development PRIVATE hexapod_practical_observation_v1 Threads::Threads)
    add_test(NAME practical_native_development COMMAND test_practical_native_development)
    set_tests_properties(practical_native_development PROPERTIES TIMEOUT 60)
    add_test(NAME practical_native_readiness_preflight COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_vertical_readiness.py)
    add_test(NAME practical_native_audit COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_practical_native_audit.py $<TARGET_FILE:test_practical_native_evidence>)
    add_executable(bench_practical_continuous tools/bench_practical_continuous.cpp)
    target_include_directories(bench_practical_continuous PRIVATE tests)
    target_link_libraries(bench_practical_continuous PRIVATE hexapod_practical_observation_v1)
    add_test(NAME practical_continuous_processing COMMAND bench_practical_continuous --self-test)
    add_test(NAME practical_native_rate_characterization COMMAND bench_practical_continuous --cadence-screen)
    add_test(NAME practical_native_phase_characterization COMMAND bench_practical_continuous --phase-screen)
    add_executable(test_practical_continuous_source tests/test_practical_continuous_source.cpp
        ../hexapod-opengl-visualiser/src/parsing/practical_local_observation.cpp
        ../hexapod-opengl-visualiser/src/parsing/json_extract.cpp)
    target_include_directories(test_practical_continuous_source PRIVATE tests ../hexapod-opengl-visualiser/include)
    target_link_libraries(test_practical_continuous_source PRIVATE hexapod_practical_observation_v1)
    add_test(NAME practical_continuous_source COMMAND test_practical_continuous_source)
    add_test(NAME practical_software_delivery_verifier COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_practical_software_delivery_verifier.py)
    add_executable(bench_practical_continuous_server tools/bench_practical_continuous_server.cpp
        ../hexapod-opengl-visualiser/src/parsing/practical_local_observation.cpp
        ../hexapod-opengl-visualiser/src/parsing/json_extract.cpp)
    target_include_directories(bench_practical_continuous_server PRIVATE tests ../hexapod-opengl-visualiser/include)
    target_link_libraries(bench_practical_continuous_server PRIVATE hexapod_practical_observation_v1)
    add_executable(bench_practical_block_source tools/bench_practical_block_source.cpp
        ../hexapod-opengl-visualiser/src/parsing/practical_local_observation.cpp
        ../hexapod-opengl-visualiser/src/parsing/json_extract.cpp)
    target_include_directories(bench_practical_block_source PRIVATE tests ../hexapod-opengl-visualiser/include)
    target_link_libraries(bench_practical_block_source PRIVATE hexapod_server_core Threads::Threads)
    add_executable(bench_practical_v1_source tools/bench_practical_v1_source.cpp
        ../hexapod-opengl-visualiser/src/parsing/practical_local_observation.cpp
        ../hexapod-opengl-visualiser/src/parsing/json_extract.cpp)
    target_include_directories(bench_practical_v1_source PRIVATE tests ../hexapod-opengl-visualiser/include)
    target_link_libraries(bench_practical_v1_source PRIVATE hexapod_practical_observation_v1)
    add_test(NAME practical_block_qualification_check COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_practical_block_qualification_check.py)
    add_executable(test_practical_joint_noise_challenge tests/test_practical_joint_noise_challenge.cpp)
    target_include_directories(test_practical_joint_noise_challenge PRIVATE tests)
    target_link_libraries(test_practical_joint_noise_challenge PRIVATE hexapod_server_core Threads::Threads)
    add_test(NAME practical_joint_noise_challenge COMMAND test_practical_joint_noise_challenge)
    # Preserve the successful range challenge as a regression, without hiding
    # the deliberately failing/unobservable flow-bias case in its JSON output.
    set_tests_properties(practical_joint_noise_challenge PROPERTIES
        PASS_REGULAR_EXPRESSION "\"twice_variance_cases_passed\":true")
    # Frozen scoring is explicit and one-shot, never an automatic CTest rerun.
    add_executable(score_practical_joint_holdout tools/score_practical_joint_holdout.cpp)
    target_include_directories(score_practical_joint_holdout PRIVATE tests)
    target_link_libraries(score_practical_joint_holdout PRIVATE hexapod_server_core Threads::Threads)
    add_executable(bench_practical_joint_server tools/bench_practical_joint_server.cpp)
    target_include_directories(bench_practical_joint_server PRIVATE tests)
    target_link_libraries(bench_practical_joint_server PRIVATE hexapod_server_core Threads::Threads)
    add_executable(bench_practical_multirate_server tools/bench_practical_multirate_server.cpp)
    target_include_directories(bench_practical_multirate_server PRIVATE tests)
    target_link_libraries(bench_practical_multirate_server PRIVATE hexapod_server_core Threads::Threads)
    add_executable(bench_practical_body_flow_server tools/bench_practical_body_flow_server.cpp)
    target_include_directories(bench_practical_body_flow_server PRIVATE tests)
    target_link_libraries(bench_practical_body_flow_server PRIVATE hexapod_server_core Threads::Threads)
    add_test(NAME practical_joint_holdout_runner COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_practical_joint_holdout_runner.py)
    add_executable(test_flow_velocity_aid tests/test_flow_velocity_aid.cpp)
    add_executable(test_body_imu_shadow tests/test_body_imu_shadow.cpp)
    target_link_libraries(test_body_imu_shadow PRIVATE hexapod_server_core)
    add_test(NAME body_imu_shadow COMMAND test_body_imu_shadow)
    add_executable(test_body_imu_tls tests/test_body_imu_tls.cpp)
    target_include_directories(test_body_imu_tls PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-pi-bridge/include)
    target_link_libraries(test_body_imu_tls PRIVATE hexapod_server_core OpenSSL::SSL OpenSSL::Crypto)
    add_test(NAME body_imu_tls_telemetry COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_body_imu_tls.py
        $<TARGET_FILE:test_body_imu_tls> $<TARGET_FILE:hexapod-server> ${CMAKE_CURRENT_SOURCE_DIR}/config.sim.txt)
    set_tests_properties(body_imu_tls_telemetry PROPERTIES TIMEOUT 20)
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-pi-bridge/build-tests/hexapod-yahboom")
        add_test(NAME body_imu_uart_capture COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_body_imu_uart.py
            ${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-pi-bridge/build-tests/hexapod-yahboom)
        set_tests_properties(body_imu_uart_capture PROPERTIES TIMEOUT 15)
        add_test(NAME body_imu_100hz_pipeline COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_body_imu_100hz_pipeline.py
            ${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-pi-bridge/build-tests/hexapod-yahboom
            $<TARGET_FILE:hexapod-server> ${CMAKE_CURRENT_SOURCE_DIR}/config.sim.txt
            ${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/hardware/imu-receipt-profile-software-100hz-v1.json)
        set_tests_properties(body_imu_100hz_pipeline PROPERTIES TIMEOUT 25)
    endif()
    target_link_libraries(test_flow_velocity_aid PRIVATE hexapod_server_core)
    add_test(NAME flow_velocity_aid COMMAND test_flow_velocity_aid)
    add_executable(test_fusion_evidence_integrity tests/test_fusion_evidence_integrity.cpp)
    target_link_libraries(test_fusion_evidence_integrity PRIVATE hexapod_server_core)
    add_test(NAME fusion_evidence_integrity COMMAND test_fusion_evidence_integrity)
    add_executable(test_flow_velocity_runtime tests/test_flow_velocity_runtime.cpp)
    target_link_libraries(test_flow_velocity_runtime PRIVATE hexapod_server_core)
    add_test(NAME flow_velocity_runtime COMMAND test_flow_velocity_runtime)
    add_test(NAME flow_velocity_physical_guard COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_flow_velocity_physical_guard.py
        $<TARGET_FILE:hexapod-server> ${CMAKE_CURRENT_SOURCE_DIR}/config.sim.txt)
    set_tests_properties(flow_velocity_physical_guard PROPERTIES TIMEOUT 10)
    target_link_libraries(test_sonar_height_aid PRIVATE hexapod_server_core)
    add_test(NAME sonar_height_aid COMMAND test_sonar_height_aid)
    add_executable(test_sonar_walking_height_aid tests/test_sonar_walking_height_aid.cpp)
    target_link_libraries(test_sonar_walking_height_aid PRIVATE hexapod_server_core)
    add_test(NAME sonar_walking_height_aid COMMAND test_sonar_walking_height_aid)
    add_executable(test_sonar_tls tests/test_sonar_tls.cpp
        # Existing sonar shares the same bounded transport with flow.
        ../hexapod-pi-bridge/src/sonar_tls_service.cpp)
    target_include_directories(test_sonar_tls PRIVATE ../hexapod-pi-bridge/include)
    target_link_libraries(test_sonar_tls PRIVATE hexapod_server_core)
    add_executable(test_optical_flow_tls tests/test_optical_flow_tls.cpp)
    target_include_directories(test_optical_flow_tls PRIVATE ../hexapod-pi-bridge/include)
    target_link_libraries(test_optical_flow_tls PRIVATE hexapod_server_core)
    add_test(NAME optical_flow_tls_telemetry COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_optical_flow_tls.py
        $<TARGET_FILE:test_optical_flow_tls> $<TARGET_FILE:hexapod-server>
        ${CMAKE_CURRENT_SOURCE_DIR}/config.sim.txt)
    set_tests_properties(optical_flow_tls_telemetry PROPERTIES TIMEOUT 25)
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-pi-bridge/build-tests/hexapod-mtf02p")
        add_test(NAME optical_flow_uart_capture COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_optical_flow_uart.py
            ${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-pi-bridge/build-tests/hexapod-mtf02p)
        set_tests_properties(optical_flow_uart_capture PROPERTIES TIMEOUT 15)
    endif()
    add_test(NAME sonar_tls_telemetry COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_sonar_tls.py $<TARGET_FILE:test_sonar_tls>
        $<TARGET_FILE:hexapod-server> ${CMAKE_CURRENT_SOURCE_DIR}/config.sim.txt)
    set_tests_properties(sonar_tls_telemetry PROPERTIES TIMEOUT 25)
    add_test(NAME sonar_tls_stream_telemetry COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_sonar_tls.py $<TARGET_FILE:test_sonar_tls>
        $<TARGET_FILE:hexapod-server> ${CMAKE_CURRENT_SOURCE_DIR}/config.sim.txt stream)
    set_tests_properties(sonar_tls_stream_telemetry PROPERTIES TIMEOUT 25)
    add_test(NAME sonar_tls_stream_faults COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_sonar_stream_faults.py
        $<TARGET_FILE:hexapod-server> ${CMAKE_CURRENT_SOURCE_DIR}/config.sim.txt)
    set_tests_properties(sonar_tls_stream_faults PROPERTIES TIMEOUT 20)
    add_test(NAME optical_flow_stream_faults COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_sonar_stream_faults.py
        $<TARGET_FILE:hexapod-server> ${CMAKE_CURRENT_SOURCE_DIR}/config.sim.txt flow)
    set_tests_properties(optical_flow_stream_faults PROPERTIES TIMEOUT 20)
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-physics-sim/build/hexapod-physics-sim")
        add_test(NAME sonar_physics_sim_telemetry COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_sonar_sim_telemetry.py
            ${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-physics-sim/build/hexapod-physics-sim
            $<TARGET_FILE:hexapod-server> ${CMAKE_CURRENT_SOURCE_DIR}/config.physics-sim.txt)
        set_tests_properties(sonar_physics_sim_telemetry PROPERTIES TIMEOUT 20)
        add_test(NAME sonar_physics_sim_height_aid COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_sonar_sim_telemetry.py
            ${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-physics-sim/build/hexapod-physics-sim
            $<TARGET_FILE:hexapod-server> ${CMAKE_CURRENT_SOURCE_DIR}/config.physics-sim.txt height-aid)
        set_tests_properties(sonar_physics_sim_height_aid PROPERTIES TIMEOUT 20)
        foreach(_sonar_walk_profile IN ITEMS tripod wave reverse)
            add_test(NAME flow_velocity_walk_${_sonar_walk_profile} COMMAND ${Python3_EXECUTABLE}
                ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_sonar_sim_walking.py
                ${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-physics-sim/build/hexapod-physics-sim
                $<TARGET_FILE:hexapod-server> ${CMAKE_CURRENT_SOURCE_DIR}/config.physics-sim-wsl.txt
                ${_sonar_walk_profile} velocity)
            set_tests_properties(flow_velocity_walk_${_sonar_walk_profile} PROPERTIES TIMEOUT 50)
            add_test(NAME sonar_physics_walk_${_sonar_walk_profile} COMMAND ${Python3_EXECUTABLE}
                ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_sonar_sim_walking.py
                ${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-physics-sim/build/hexapod-physics-sim
                $<TARGET_FILE:hexapod-server> ${CMAKE_CURRENT_SOURCE_DIR}/config.physics-sim-wsl.txt
                ${_sonar_walk_profile})
            set_tests_properties(sonar_physics_walk_${_sonar_walk_profile} PROPERTIES TIMEOUT 50)
        endforeach()
        add_test(NAME flow_velocity_turn_in_place COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_sonar_sim_walking.py
            ${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-physics-sim/build/hexapod-physics-sim
            $<TARGET_FILE:hexapod-server> ${CMAKE_CURRENT_SOURCE_DIR}/config.physics-sim-wsl.txt turn velocity)
        set_tests_properties(flow_velocity_turn_in_place PROPERTIES TIMEOUT 50)
        add_test(NAME flow_velocity_sonar_combined COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_sonar_sim_walking.py
            ${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-physics-sim/build/hexapod-physics-sim
            $<TARGET_FILE:hexapod-server> ${CMAKE_CURRENT_SOURCE_DIR}/config.physics-sim-wsl.txt tripod combined)
        set_tests_properties(flow_velocity_sonar_combined PROPERTIES TIMEOUT 50)
        add_test(NAME optical_flow_physics_telemetry COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_optical_flow_sim_telemetry.py
            ${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-physics-sim/build/hexapod-physics-sim
            $<TARGET_FILE:hexapod-server> ${CMAKE_CURRENT_SOURCE_DIR}/config.physics-sim-wsl.txt)
        set_tests_properties(optical_flow_physics_telemetry PROPERTIES TIMEOUT 15)
    endif()

    add_executable(test_replay_logging tests/test_replay_logging.cpp)
    target_link_libraries(test_replay_logging PRIVATE hexapod_server_core)
    add_test(NAME replay_logging COMMAND test_replay_logging)

    add_executable(test_locomotion_regression_suite tests/test_locomotion_regression_suite.cpp)
    target_link_libraries(test_locomotion_regression_suite PRIVATE hexapod_server_core)
    add_test(
        NAME locomotion_regression_suite
        COMMAND ${CMAKE_COMMAND} -E env
                HEXAPOD_PHYSICS_SIM_EXE=${_HEXAPOD_PHYSICS_SIM_EXE}
                $<TARGET_FILE:test_locomotion_regression_suite> --profile canonical)
    set_tests_properties(locomotion_regression_suite PROPERTIES TIMEOUT 3600)

    add_test(
        NAME locomotion_regression_suite_stress
        COMMAND ${CMAKE_COMMAND} -E env
                HEXAPOD_PHYSICS_SIM_EXE=${_HEXAPOD_PHYSICS_SIM_EXE}
                $<TARGET_FILE:test_locomotion_regression_suite> --profile stress)
    set_tests_properties(locomotion_regression_suite_stress PROPERTIES TIMEOUT 3600 LABELS "locomotion-stress")

    add_test(
        NAME locomotion_regression_suite_long_walk_tilt_safety
        COMMAND ${CMAKE_COMMAND} -E env
                HEXAPOD_PHYSICS_SIM_EXE=${_HEXAPOD_PHYSICS_SIM_EXE}
                $<TARGET_FILE:test_locomotion_regression_suite> --case long_walk_injected_tilt_safety)
    set_tests_properties(locomotion_regression_suite_long_walk_tilt_safety PROPERTIES
        TIMEOUT 3600 LABELS "locomotion-safety")

    add_executable(test_motion_performance_suite tests/test_motion_performance_suite.cpp)
    target_link_libraries(test_motion_performance_suite PRIVATE hexapod_server_core)
    add_test(
        NAME motion_performance_suite
        COMMAND ${CMAKE_COMMAND} -E env
                HEXAPOD_PHYSICS_SIM_EXE=${_HEXAPOD_PHYSICS_SIM_EXE}
                $<TARGET_FILE:test_motion_performance_suite> --profile smoke)
    set_tests_properties(motion_performance_suite PROPERTIES TIMEOUT 1800)
    add_test(
        NAME motion_performance_suite_long
        COMMAND ${CMAKE_COMMAND} -E env
                HEXAPOD_PHYSICS_SIM_EXE=${_HEXAPOD_PHYSICS_SIM_EXE}
                $<TARGET_FILE:test_motion_performance_suite> --profile full)
    set_tests_properties(motion_performance_suite_long PROPERTIES TIMEOUT 3600 LABELS "motion-performance-long")


    # Exact-time planar estimator experiment: deliberately not linked into core/runtime.
    add_executable(test_relative_navigation_filter
        tests/test_relative_navigation_filter.cpp
        tests/support/relative_navigation_filter.cpp)
    target_compile_options(test_relative_navigation_filter PRIVATE -Wall -Wextra -Werror)
    add_test(NAME relative_navigation_filter COMMAND test_relative_navigation_filter)
    add_executable(test_relative_navigation_sensor_comparison
        tests/test_relative_navigation_sensor_comparison.cpp
        tests/support/relative_navigation_sensor_model.cpp
        tests/support/relative_navigation_filter.cpp
        src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_sensor_comparison PRIVATE
        include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_sensor_comparison PRIVATE -Wall -Wextra -Werror)
    add_test(NAME relative_navigation_sensor_comparison COMMAND test_relative_navigation_sensor_comparison)
    set_tests_properties(relative_navigation_sensor_comparison PROPERTIES TIMEOUT 120)
    add_executable(test_relative_navigation_shared_inputs
        tests/test_relative_navigation_shared_inputs.cpp tests/support/relative_navigation_shared_inputs.cpp
        tests/support/relative_navigation_sensor_model.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_shared_inputs PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_shared_inputs PRIVATE -Wall -Wextra -Werror)
    add_test(NAME relative_navigation_shared_inputs COMMAND test_relative_navigation_shared_inputs)
    set_tests_properties(relative_navigation_shared_inputs PROPERTIES TIMEOUT 60)
    add_executable(test_relative_navigation_shared_trajectory tests/test_relative_navigation_shared_trajectory.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_shared_trajectory PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_shared_trajectory PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_shared_trajectory PRIVATE Threads::Threads)
    add_test(NAME relative_navigation_shared_trajectory COMMAND test_relative_navigation_shared_trajectory)
    set_tests_properties(relative_navigation_shared_trajectory PROPERTIES TIMEOUT 120)
    add_executable(test_relative_navigation_shared_coverage tests/test_relative_navigation_shared_coverage.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_shared_coverage PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_shared_coverage PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_shared_coverage PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_shared_coverage_contracts COMMAND test_relative_navigation_shared_coverage --contracts-only)
    add_test(NAME relative_navigation_shared_coverage COMMAND test_relative_navigation_shared_coverage --runs 128 --steps 24)
    set_tests_properties(relative_navigation_shared_coverage_contracts PROPERTIES TIMEOUT 30)
    set_tests_properties(relative_navigation_shared_coverage PROPERTIES TIMEOUT 600)
    add_executable(test_relative_navigation_continuous_inputs tests/test_relative_navigation_continuous_inputs.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_continuous_inputs PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_continuous_inputs PRIVATE -Wall -Wextra -Werror)
    add_test(NAME relative_navigation_continuous_inputs COMMAND test_relative_navigation_continuous_inputs)
    set_tests_properties(relative_navigation_continuous_inputs PROPERTIES TIMEOUT 120)
    add_executable(test_relative_navigation_nonlinear_moments tests/test_relative_navigation_nonlinear_moments.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_nonlinear_moments PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_nonlinear_moments PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_nonlinear_moments PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_nonlinear_moment_contracts COMMAND test_relative_navigation_nonlinear_moments)
    set_tests_properties(relative_navigation_nonlinear_moment_contracts PROPERTIES TIMEOUT 120)
    add_test(NAME relative_navigation_joint_chart_contracts COMMAND test_relative_navigation_continuous_inputs --joint-chart-contracts)
    set_tests_properties(relative_navigation_joint_chart_contracts PROPERTIES TIMEOUT 300)
    add_executable(test_relative_navigation_posterior_update tests/test_relative_navigation_posterior_update.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_posterior_update PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_posterior_update PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_posterior_update PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_posterior_update_contracts COMMAND test_relative_navigation_posterior_update)
    set_tests_properties(relative_navigation_posterior_update_contracts PROPERTIES TIMEOUT 120)
    add_executable(test_relative_navigation_latent_law tests/test_relative_navigation_latent_law.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_latent_law PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_latent_law PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_latent_law PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_latent_law_contracts COMMAND test_relative_navigation_latent_law)
    set_tests_properties(relative_navigation_latent_law_contracts PROPERTIES TIMEOUT 120)
    add_executable(test_relative_navigation_latent_trajectory tests/test_relative_navigation_latent_trajectory.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_latent_trajectory PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_latent_trajectory PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_latent_trajectory PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_latent_chronological_contracts COMMAND test_relative_navigation_latent_trajectory)
    set_tests_properties(relative_navigation_latent_chronological_contracts PROPERTIES TIMEOUT 120)
    add_executable(test_relative_navigation_local_mixture_batch tests/test_relative_navigation_local_mixture_batch.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_local_mixture_batch PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_local_mixture_batch PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_local_mixture_batch PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_local_mixture_batch_contracts COMMAND test_relative_navigation_local_mixture_batch)
    set_tests_properties(relative_navigation_local_mixture_batch_contracts PROPERTIES TIMEOUT 120)
    add_executable(test_relative_navigation_conditional_blocks tests/test_relative_navigation_conditional_blocks.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_conditional_blocks PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_conditional_blocks PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_conditional_blocks PRIVATE nlohmann_json::nlohmann_json)
    add_executable(relative_navigation_reference_validator tools/relative_navigation_reference_validator.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(relative_navigation_reference_validator PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(relative_navigation_reference_validator PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(relative_navigation_reference_validator PRIVATE nlohmann_json::nlohmann_json)
    add_executable(relative_navigation_model_conditional_replay tools/relative_navigation_model_conditional_replay.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(relative_navigation_model_conditional_replay PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(relative_navigation_model_conditional_replay PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(relative_navigation_model_conditional_replay PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_model_conditional_replay_contracts COMMAND relative_navigation_model_conditional_replay --contracts)
    set_tests_properties(relative_navigation_model_conditional_replay_contracts PROPERTIES TIMEOUT 30)
    add_test(NAME relative_navigation_conditional_block_contracts COMMAND test_relative_navigation_conditional_blocks)
    set_tests_properties(relative_navigation_conditional_block_contracts PROPERTIES TIMEOUT 180)
    add_test(NAME relative_navigation_joint_marginal_contracts COMMAND test_relative_navigation_conditional_blocks --joint-contracts)
    set_tests_properties(relative_navigation_joint_marginal_contracts PROPERTIES TIMEOUT 120)
    add_test(NAME relative_navigation_joint_reference_contracts COMMAND test_relative_navigation_conditional_blocks --reference-contracts)
    set_tests_properties(relative_navigation_joint_reference_contracts PROPERTIES TIMEOUT 120)
    add_test(NAME relative_navigation_temperature_bridge_contracts COMMAND test_relative_navigation_conditional_blocks --temperature-contracts)
    set_tests_properties(relative_navigation_temperature_bridge_contracts PROPERTIES TIMEOUT 180)
    add_test(NAME relative_navigation_collapsed_temperature_contracts COMMAND test_relative_navigation_conditional_blocks --collapsed-temperature-contracts)
    set_tests_properties(relative_navigation_collapsed_temperature_contracts PROPERTIES TIMEOUT 180)
    add_test(NAME relative_navigation_ordered_motion_contracts COMMAND test_relative_navigation_conditional_blocks --motion-feature-contracts)
    set_tests_properties(relative_navigation_ordered_motion_contracts PROPERTIES TIMEOUT 180)
    add_test(NAME relative_navigation_fault_context_contracts COMMAND test_relative_navigation_conditional_blocks --fault-context-contracts)
    set_tests_properties(relative_navigation_fault_context_contracts PROPERTIES TIMEOUT 120)
    add_test(NAME relative_navigation_collapsed_block_contracts COMMAND test_relative_navigation_conditional_blocks --collapsed-block-contracts)
    set_tests_properties(relative_navigation_collapsed_block_contracts PROPERTIES TIMEOUT 180)
    add_test(NAME relative_navigation_context_move_contracts COMMAND test_relative_navigation_conditional_blocks --context-move-contracts)
    set_tests_properties(relative_navigation_context_move_contracts PROPERTIES TIMEOUT 180)
    add_test(NAME relative_navigation_context_slice_contracts COMMAND test_relative_navigation_conditional_blocks --context-slice-contracts)
    set_tests_properties(relative_navigation_context_slice_contracts PROPERTIES TIMEOUT 180)
    add_test(NAME relative_navigation_fixture_description_contracts COMMAND test_relative_navigation_conditional_blocks --fixture-description-contracts)
    set_tests_properties(relative_navigation_fixture_description_contracts PROPERTIES TIMEOUT 30)
    add_executable(test_relative_navigation_chain_comparison tests/test_relative_navigation_chain_comparison.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_chain_comparison PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_chain_comparison PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_chain_comparison PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_chain_comparison_contracts COMMAND test_relative_navigation_chain_comparison)
    set_tests_properties(relative_navigation_chain_comparison_contracts PROPERTIES TIMEOUT 30)
    add_executable(test_relative_navigation_matched_candidate tests/test_relative_navigation_matched_candidate.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_matched_candidate PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_matched_candidate PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_matched_candidate PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_matched_candidate_contracts COMMAND test_relative_navigation_matched_candidate)
    set_tests_properties(relative_navigation_matched_candidate_contracts PROPERTIES TIMEOUT 60)
    add_executable(test_relative_navigation_local_window_oracle tests/test_relative_navigation_local_window_oracle.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_local_window_oracle PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_local_window_oracle PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_local_window_oracle PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_local_window_oracle_contracts COMMAND test_relative_navigation_local_window_oracle)
    set_tests_properties(relative_navigation_local_window_oracle_contracts PROPERTIES TIMEOUT 60)
    add_executable(test_relative_navigation_prefix_identity tests/test_relative_navigation_prefix_identity.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_prefix_identity PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_prefix_identity PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_prefix_identity PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_prefix_identity_contracts COMMAND test_relative_navigation_prefix_identity)
    set_tests_properties(relative_navigation_prefix_identity_contracts PROPERTIES TIMEOUT 30)
    add_executable(test_relative_navigation_node_effects tests/test_relative_navigation_node_effects.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_node_effects PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_node_effects PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_node_effects PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_node_effects_contracts COMMAND test_relative_navigation_node_effects)
    set_tests_properties(relative_navigation_node_effects_contracts PROPERTIES TIMEOUT 30)
    add_executable(test_relative_navigation_branch_stages tests/test_relative_navigation_branch_stages.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_branch_stages PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_branch_stages PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_branch_stages PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_branch_stages_contracts COMMAND test_relative_navigation_branch_stages)
    set_tests_properties(relative_navigation_branch_stages_contracts PROPERTIES TIMEOUT 60)
    add_executable(test_relative_navigation_mixture_moments tests/test_relative_navigation_mixture_moments.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_mixture_moments PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_mixture_moments PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_mixture_moments PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_mixture_moments_contracts COMMAND test_relative_navigation_mixture_moments)
    set_tests_properties(relative_navigation_mixture_moments_contracts PROPERTIES TIMEOUT 60)
    add_executable(test_relative_navigation_shape_candidate tests/test_relative_navigation_shape_candidate.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_shape_candidate PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_shape_candidate PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_shape_candidate PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_shape_candidate_contracts COMMAND test_relative_navigation_shape_candidate)
    set_tests_properties(relative_navigation_shape_candidate_contracts PROPERTIES TIMEOUT 60)
    add_executable(test_relative_navigation_fault_paths tests/test_relative_navigation_fault_paths.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_fault_paths PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_fault_paths PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_fault_paths PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_fault_paths_contracts COMMAND test_relative_navigation_fault_paths)
    set_tests_properties(relative_navigation_fault_paths_contracts PROPERTIES TIMEOUT 60)
    add_executable(test_relative_navigation_joint_annealing tests/test_relative_navigation_joint_annealing.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_joint_annealing PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_joint_annealing PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_joint_annealing PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_joint_annealing_contracts COMMAND test_relative_navigation_joint_annealing)
    set_tests_properties(relative_navigation_joint_annealing_contracts PROPERTIES TIMEOUT 60)
    add_executable(test_relative_navigation_node_marginal_smc tests/test_relative_navigation_node_marginal_smc.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_node_marginal_smc PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_node_marginal_smc PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_node_marginal_smc PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_node_marginal_smc_contracts COMMAND test_relative_navigation_node_marginal_smc)
    set_tests_properties(relative_navigation_node_marginal_smc_contracts PROPERTIES TIMEOUT 60)
    add_executable(test_relative_navigation_prefix_innovation tests/test_relative_navigation_prefix_innovation.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_prefix_innovation PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_prefix_innovation PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_prefix_innovation PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_prefix_innovation_contracts COMMAND test_relative_navigation_prefix_innovation)
    set_tests_properties(relative_navigation_prefix_innovation_contracts PROPERTIES TIMEOUT 60)
    add_executable(test_relative_navigation_chronological_recursion tests/test_relative_navigation_chronological_recursion.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_chronological_recursion PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_chronological_recursion PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_chronological_recursion PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_chronological_recursion_contracts COMMAND test_relative_navigation_chronological_recursion)
    set_tests_properties(relative_navigation_chronological_recursion_contracts PROPERTIES TIMEOUT 120)
    add_executable(test_relative_navigation_chronological_rbpf tests/test_relative_navigation_chronological_rbpf.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_chronological_rbpf PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_chronological_rbpf PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_chronological_rbpf PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_chronological_rbpf_contracts COMMAND test_relative_navigation_chronological_rbpf)
    set_tests_properties(relative_navigation_chronological_rbpf_contracts PROPERTIES TIMEOUT 180)
    add_executable(test_relative_navigation_chronological_csmc tests/test_relative_navigation_chronological_csmc.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_chronological_csmc PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_chronological_csmc PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_chronological_csmc PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_chronological_csmc_contracts COMMAND test_relative_navigation_chronological_csmc)
    set_tests_properties(relative_navigation_chronological_csmc_contracts PROPERTIES TIMEOUT 240)

    add_executable(test_relative_navigation_joint_trajectory_solver tests/test_relative_navigation_joint_trajectory_solver.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_joint_trajectory_solver PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_joint_trajectory_solver PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_joint_trajectory_solver PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_joint_trajectory_solver_contracts COMMAND test_relative_navigation_joint_trajectory_solver)
    set_tests_properties(relative_navigation_joint_trajectory_solver_contracts PROPERTIES TIMEOUT 240)
    add_executable(test_relative_navigation_joint_proposal_integral tests/test_relative_navigation_joint_proposal_integral.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_joint_proposal_integral PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_joint_proposal_integral PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_joint_proposal_integral PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_joint_proposal_integral_contracts COMMAND test_relative_navigation_joint_proposal_integral)
    set_tests_properties(relative_navigation_joint_proposal_integral_contracts PROPERTIES TIMEOUT 240)
    add_executable(test_relative_navigation_measurement_subspace tests/test_relative_navigation_measurement_subspace.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_measurement_subspace PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_measurement_subspace PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_measurement_subspace PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_measurement_subspace_contracts COMMAND test_relative_navigation_measurement_subspace)
    set_tests_properties(relative_navigation_measurement_subspace_contracts PROPERTIES TIMEOUT 180)
    add_executable(test_relative_navigation_subspace_chain tests/test_relative_navigation_subspace_chain.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_subspace_chain PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_subspace_chain PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_subspace_chain PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_subspace_chain_contracts COMMAND test_relative_navigation_subspace_chain)
    set_tests_properties(relative_navigation_subspace_chain_contracts PROPERTIES TIMEOUT 180)
    add_executable(test_relative_navigation_joint_quadratic_export tests/test_relative_navigation_joint_quadratic_export.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_joint_quadratic_export PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_joint_quadratic_export PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_joint_quadratic_export PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_joint_quadratic_export_contracts COMMAND test_relative_navigation_joint_quadratic_export)
    set_tests_properties(relative_navigation_joint_quadratic_export_contracts PROPERTIES TIMEOUT 180)
    add_executable(test_relative_navigation_physical_boundary tests/test_relative_navigation_physical_boundary.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_physical_boundary PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_physical_boundary PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_physical_boundary PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_physical_boundary_contracts COMMAND test_relative_navigation_physical_boundary)
    set_tests_properties(relative_navigation_physical_boundary_contracts PROPERTIES TIMEOUT 180)
    add_executable(test_relative_navigation_physical_recursive_session tests/test_relative_navigation_physical_recursive_session.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_physical_recursive_session PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_physical_recursive_session PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_physical_recursive_session PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_physical_recursive_session_contracts COMMAND test_relative_navigation_physical_recursive_session)
    set_tests_properties(relative_navigation_physical_recursive_session_contracts PROPERTIES TIMEOUT 180)
    add_executable(test_relative_navigation_conditional_motion_separator tests/test_relative_navigation_conditional_motion_separator.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_conditional_motion_separator PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_conditional_motion_separator PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_conditional_motion_separator PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_conditional_motion_separator_contracts COMMAND test_relative_navigation_conditional_motion_separator)
    set_tests_properties(relative_navigation_conditional_motion_separator_contracts PROPERTIES TIMEOUT 180)
    add_executable(test_relative_navigation_bounded_nonlinear_rbpf tests/test_relative_navigation_bounded_nonlinear_rbpf.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_bounded_nonlinear_rbpf PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_bounded_nonlinear_rbpf PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_bounded_nonlinear_rbpf PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_bounded_nonlinear_rbpf_contracts COMMAND test_relative_navigation_bounded_nonlinear_rbpf)
    set_tests_properties(relative_navigation_bounded_nonlinear_rbpf_contracts PROPERTIES TIMEOUT 180)
    add_executable(test_relative_navigation_nonlinear_rbpf_session tests/test_relative_navigation_nonlinear_rbpf_session.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_nonlinear_rbpf_session PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_nonlinear_rbpf_session PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_nonlinear_rbpf_session PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_nonlinear_rbpf_session_contracts COMMAND test_relative_navigation_nonlinear_rbpf_session)
    set_tests_properties(relative_navigation_nonlinear_rbpf_session_contracts PROPERTIES TIMEOUT 180)
    add_executable(test_relative_navigation_node_pool tests/test_relative_navigation_node_pool.cpp)
    target_compile_options(test_relative_navigation_node_pool PRIVATE -Wall -Wextra -Werror)
    add_test(NAME relative_navigation_node_pool_contracts COMMAND test_relative_navigation_node_pool)
    set_tests_properties(relative_navigation_node_pool_contracts PROPERTIES TIMEOUT 30)
    add_executable(test_relative_navigation_resample_move_oracle tests/test_relative_navigation_resample_move_oracle.cpp)
    target_compile_options(test_relative_navigation_resample_move_oracle PRIVATE -Wall -Wextra -Werror)
    add_test(NAME relative_navigation_resample_move_oracle_contracts COMMAND test_relative_navigation_resample_move_oracle)
    set_tests_properties(relative_navigation_resample_move_oracle_contracts PROPERTIES TIMEOUT 30)
    add_executable(test_relative_navigation_full_history_particle_gibbs_oracle tests/test_relative_navigation_full_history_particle_gibbs_oracle.cpp)
    target_compile_options(test_relative_navigation_full_history_particle_gibbs_oracle PRIVATE -Wall -Wextra -Werror)
    add_test(NAME relative_navigation_full_history_particle_gibbs_oracle_contracts COMMAND test_relative_navigation_full_history_particle_gibbs_oracle)
    set_tests_properties(relative_navigation_full_history_particle_gibbs_oracle_contracts PROPERTIES TIMEOUT 30)
    add_executable(test_relative_navigation_full_history_pg tests/test_relative_navigation_full_history_pg.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_full_history_pg PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_full_history_pg PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_full_history_pg PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_full_history_pg_contracts COMMAND test_relative_navigation_full_history_pg)
    set_tests_properties(relative_navigation_full_history_pg_contracts PROPERTIES TIMEOUT 180)
    add_executable(test_relative_navigation_chronological_likelihood tests/test_relative_navigation_chronological_likelihood.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_chronological_likelihood PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_chronological_likelihood PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_chronological_likelihood PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_chronological_likelihood_contracts COMMAND test_relative_navigation_chronological_likelihood)
    set_tests_properties(relative_navigation_chronological_likelihood_contracts PROPERTIES TIMEOUT 180)
    add_executable(test_relative_navigation_original_fault_history tests/test_relative_navigation_original_fault_history.cpp)
    target_compile_options(test_relative_navigation_original_fault_history PRIVATE -Wall -Wextra -Werror)
    add_test(NAME relative_navigation_original_fault_history_contracts COMMAND test_relative_navigation_original_fault_history)
    set_tests_properties(relative_navigation_original_fault_history_contracts PROPERTIES TIMEOUT 30)
    add_executable(test_relative_navigation_original_innovation_schedule tests/test_relative_navigation_original_innovation_schedule.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_original_innovation_schedule PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_original_innovation_schedule PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_original_innovation_schedule PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_original_innovation_schedule_contracts COMMAND test_relative_navigation_original_innovation_schedule)
    set_tests_properties(relative_navigation_original_innovation_schedule_contracts PROPERTIES TIMEOUT 180)
    add_executable(test_relative_navigation_wide_chronological_likelihood tests/test_relative_navigation_wide_chronological_likelihood.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_wide_chronological_likelihood PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_wide_chronological_likelihood PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_wide_chronological_likelihood PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_wide_chronological_likelihood_contracts COMMAND test_relative_navigation_wide_chronological_likelihood)
    set_tests_properties(relative_navigation_wide_chronological_likelihood_contracts PROPERTIES TIMEOUT 600)
    add_executable(test_relative_navigation_wide_prefix_replay tests/test_relative_navigation_wide_prefix_replay.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_wide_prefix_replay PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_wide_prefix_replay PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_wide_prefix_replay PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_wide_prefix_replay_contracts COMMAND test_relative_navigation_wide_prefix_replay)
    set_tests_properties(relative_navigation_wide_prefix_replay_contracts PROPERTIES TIMEOUT 300)
    add_executable(test_relative_navigation_wide_history_pg tests/test_relative_navigation_wide_history_pg.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_wide_history_pg PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_wide_history_pg PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_wide_history_pg PRIVATE nlohmann_json::nlohmann_json Threads::Threads)
    add_test(NAME relative_navigation_wide_history_pg_contracts COMMAND test_relative_navigation_wide_history_pg)
    set_tests_properties(relative_navigation_wide_history_pg_contracts PROPERTIES TIMEOUT 600)
    add_executable(test_relative_navigation_innovation_bridge tests/test_relative_navigation_innovation_bridge.cpp)
    target_compile_options(test_relative_navigation_innovation_bridge PRIVATE -Wall -Wextra -Werror)
    add_test(NAME relative_navigation_innovation_bridge_contracts COMMAND test_relative_navigation_innovation_bridge)
    set_tests_properties(relative_navigation_innovation_bridge_contracts PROPERTIES TIMEOUT 30)
    add_executable(test_relative_navigation_innovation_bridge_sweep tests/test_relative_navigation_innovation_bridge_sweep.cpp)
    target_compile_options(test_relative_navigation_innovation_bridge_sweep PRIVATE -Wall -Wextra -Werror)
    add_test(NAME relative_navigation_innovation_bridge_sweep_contracts COMMAND test_relative_navigation_innovation_bridge_sweep)
    set_tests_properties(relative_navigation_innovation_bridge_sweep_contracts PROPERTIES TIMEOUT 30)
    add_executable(test_relative_navigation_independent_chain_executor tests/test_relative_navigation_independent_chain_executor.cpp)
    target_compile_options(test_relative_navigation_independent_chain_executor PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_independent_chain_executor PRIVATE Threads::Threads)
    add_test(NAME relative_navigation_independent_chain_executor_contracts COMMAND test_relative_navigation_independent_chain_executor)
    set_tests_properties(relative_navigation_independent_chain_executor_contracts PROPERTIES TIMEOUT 30)
    add_executable(test_relative_navigation_full_path_memo tests/test_relative_navigation_full_path_memo.cpp)
    target_compile_options(test_relative_navigation_full_path_memo PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_full_path_memo PRIVATE Threads::Threads)
    add_test(NAME relative_navigation_full_path_memo_contracts COMMAND test_relative_navigation_full_path_memo)
    set_tests_properties(relative_navigation_full_path_memo_contracts PROPERTIES TIMEOUT 30)
    add_executable(test_relative_navigation_conditional_normalizer tests/test_relative_navigation_conditional_normalizer.cpp)
    target_compile_options(test_relative_navigation_conditional_normalizer PRIVATE -Wall -Wextra -Werror)
    add_test(NAME relative_navigation_conditional_normalizer_contracts COMMAND test_relative_navigation_conditional_normalizer)
    set_tests_properties(relative_navigation_conditional_normalizer_contracts PROPERTIES TIMEOUT 30)
    add_executable(test_relative_navigation_conditional_reference tests/test_relative_navigation_conditional_reference.cpp)
    target_compile_options(test_relative_navigation_conditional_reference PRIVATE -Wall -Wextra -Werror)
    add_test(NAME relative_navigation_conditional_reference_contracts COMMAND test_relative_navigation_conditional_reference)
    set_tests_properties(relative_navigation_conditional_reference_contracts PROPERTIES TIMEOUT 60)
    add_executable(test_relative_navigation_fixed_node_history_pg tests/test_relative_navigation_fixed_node_history_pg.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_fixed_node_history_pg PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_fixed_node_history_pg PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_fixed_node_history_pg PRIVATE nlohmann_json::nlohmann_json Threads::Threads)
    add_test(NAME relative_navigation_fixed_node_history_pg_contracts COMMAND test_relative_navigation_fixed_node_history_pg)
    set_tests_properties(relative_navigation_fixed_node_history_pg_contracts PROPERTIES TIMEOUT 120)
    add_executable(relative_navigation_fixed_node_reference tools/relative_navigation_fixed_node_reference.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(relative_navigation_fixed_node_reference PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(relative_navigation_fixed_node_reference PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(relative_navigation_fixed_node_reference PRIVATE nlohmann_json::nlohmann_json Threads::Threads)
    add_test(NAME relative_navigation_conditional_reference_runner_contracts
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/run_relative_navigation_conditional_reference.py --self-test)
    set_tests_properties(relative_navigation_conditional_reference_runner_contracts PROPERTIES TIMEOUT 30)
    add_test(NAME relative_navigation_conditional_reference_auditor_contracts
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_relative_navigation_conditional_reference.py --self-test)
    set_tests_properties(relative_navigation_conditional_reference_auditor_contracts PROPERTIES TIMEOUT 30)
    add_test(NAME relative_navigation_conditional_weight_coupling_contracts
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_relative_navigation_conditional_weight_coupling.py --self-test)
    set_tests_properties(relative_navigation_conditional_weight_coupling_contracts PROPERTIES TIMEOUT 30)
    add_executable(test_relative_navigation_gaussian_fault_cavity
        tests/test_relative_navigation_gaussian_fault_cavity.cpp
        tests/support/relative_navigation_exposure.cpp
        src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_gaussian_fault_cavity PRIVATE
        include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_gaussian_fault_cavity PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_gaussian_fault_cavity PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_gaussian_fault_cavity_contracts COMMAND test_relative_navigation_gaussian_fault_cavity)
    set_tests_properties(relative_navigation_gaussian_fault_cavity_contracts PROPERTIES TIMEOUT 30)
    add_executable(test_relative_navigation_fault_cavity_trajectory
        tests/test_relative_navigation_fault_cavity_trajectory.cpp
        tests/support/relative_navigation_exposure.cpp
        tests/support/relative_navigation_filter.cpp
        src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_fault_cavity_trajectory PRIVATE
        include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_fault_cavity_trajectory PRIVATE -Wall -Wextra -Werror)
    add_test(NAME relative_navigation_fault_cavity_trajectory COMMAND test_relative_navigation_fault_cavity_trajectory)
    set_tests_properties(relative_navigation_fault_cavity_trajectory PROPERTIES TIMEOUT 60)
    add_executable(test_relative_navigation_rbpf_worker tests/test_relative_navigation_rbpf_worker.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_rbpf_worker PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_rbpf_worker PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_rbpf_worker PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_rbpf_worker_contracts COMMAND test_relative_navigation_rbpf_worker)
    set_tests_properties(relative_navigation_rbpf_worker_contracts PROPERTIES TIMEOUT 60)
    add_executable(test_relative_navigation_rbpf_sustained tests/test_relative_navigation_rbpf_sustained.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_rbpf_sustained PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_rbpf_sustained PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_rbpf_sustained PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_rbpf_sustained_contracts COMMAND test_relative_navigation_rbpf_sustained)
    set_tests_properties(relative_navigation_rbpf_sustained_contracts PROPERTIES TIMEOUT 30)
    add_executable(test_relative_navigation_rbpf_history tests/test_relative_navigation_rbpf_history.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_rbpf_history PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_rbpf_history PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_rbpf_history PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_rbpf_history_contracts COMMAND test_relative_navigation_rbpf_history)
    set_tests_properties(relative_navigation_rbpf_history_contracts PROPERTIES TIMEOUT 30)
    add_executable(test_relative_navigation_sparse_batch tests/test_relative_navigation_sparse_batch.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_sparse_batch PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_sparse_batch PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_sparse_batch PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_sparse_batch_contracts COMMAND test_relative_navigation_sparse_batch)
    set_tests_properties(relative_navigation_sparse_batch_contracts PROPERTIES TIMEOUT 180)
    add_executable(test_relative_navigation_bounded_history tests/test_relative_navigation_bounded_history.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_bounded_history PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_bounded_history PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_bounded_history PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_bounded_history_contracts COMMAND test_relative_navigation_bounded_history)
    set_tests_properties(relative_navigation_bounded_history_contracts PROPERTIES TIMEOUT 180)
    add_executable(test_relative_navigation_bounded_history_screen tests/test_relative_navigation_bounded_history_screen.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_bounded_history_screen PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_bounded_history_screen PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_bounded_history_screen PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_bounded_history_screen_contracts COMMAND test_relative_navigation_bounded_history_screen)
    set_tests_properties(relative_navigation_bounded_history_screen_contracts PROPERTIES TIMEOUT 120)
    add_executable(test_relative_navigation_observability tests/test_relative_navigation_observability.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_observability PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_observability PRIVATE -Wall -Wextra -Werror)
    target_compile_definitions(test_relative_navigation_observability PRIVATE
        "E1_UTILITY_REPORT=\"${CMAKE_SOURCE_DIR}/../docs/testing-baselines/hardware/fusion-observability-utility-report-2026-10-19-01.json\"")
    target_link_libraries(test_relative_navigation_observability PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_observability_contracts COMMAND test_relative_navigation_observability)
    set_tests_properties(relative_navigation_observability_contracts PROPERTIES TIMEOUT 180)
    add_executable(test_relative_navigation_stage2_accuracy tests/test_relative_navigation_stage2_accuracy.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_stage2_accuracy PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_stage2_accuracy PRIVATE -Wall -Wextra -Werror)
    target_compile_definitions(test_relative_navigation_stage2_accuracy PRIVATE
        "STAGE2_FILTERED_PREFIX_REPORT=\"${CMAKE_SOURCE_DIR}/../docs/testing-baselines/hardware/fusion-filtered-prefix-report-2026-10-19-01.json\""
        "STAGE2_BRANCH_STAGE_REPORT=\"${CMAKE_SOURCE_DIR}/../docs/testing-baselines/hardware/fusion-branch-stage-report-2026-10-19-01.json\""
        "STAGE2_MIXTURE_MOMENT_REPORT=\"${CMAKE_SOURCE_DIR}/../docs/testing-baselines/hardware/fusion-mixture-moment-report-2026-10-19-01.json\""
        "STAGE2_SHAPE_CANDIDATE_REPORT=\"${CMAKE_SOURCE_DIR}/../docs/testing-baselines/hardware/fusion-shape-candidate-report-2026-10-19-01.json\"")
    target_link_libraries(test_relative_navigation_stage2_accuracy PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_stage2_accuracy_contracts COMMAND test_relative_navigation_stage2_accuracy)
    set_tests_properties(relative_navigation_stage2_accuracy_contracts PROPERTIES TIMEOUT 120)
    add_executable(test_relative_navigation_prediction_update_identity
        tests/test_relative_navigation_prediction_update_identity.cpp)
    target_include_directories(test_relative_navigation_prediction_update_identity PRIVATE include ../hexapod-common/include)
    target_compile_options(test_relative_navigation_prediction_update_identity PRIVATE -Wall -Wextra -Werror)
    target_compile_definitions(test_relative_navigation_prediction_update_identity PRIVATE
        "STAGE2_BRANCH_STAGE_REPORT=\"${CMAKE_SOURCE_DIR}/../docs/testing-baselines/hardware/fusion-branch-stage-report-2026-10-19-01.json\"")
    target_link_libraries(test_relative_navigation_prediction_update_identity PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_prediction_update_identity_contracts
        COMMAND test_relative_navigation_prediction_update_identity)
    set_tests_properties(relative_navigation_prediction_update_identity_contracts PROPERTIES TIMEOUT 30)
    add_executable(test_relative_navigation_stage3_cost tests/test_relative_navigation_stage3_cost.cpp)
    target_include_directories(test_relative_navigation_stage3_cost PRIVATE include ../hexapod-common/include)
    target_compile_options(test_relative_navigation_stage3_cost PRIVATE -Wall -Wextra -Werror)
    target_compile_definitions(test_relative_navigation_stage3_cost PRIVATE
        "STAGE2_MIXTURE_MOMENT_REPORT=\"${CMAKE_SOURCE_DIR}/../docs/testing-baselines/hardware/fusion-mixture-moment-report-2026-10-19-01.json\""
        "STAGE2_SHAPE_CANDIDATE_REPORT=\"${CMAKE_SOURCE_DIR}/../docs/testing-baselines/hardware/fusion-shape-candidate-report-2026-10-19-01.json\"")
    target_link_libraries(test_relative_navigation_stage3_cost PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_stage3_cost_contracts COMMAND test_relative_navigation_stage3_cost)
    set_tests_properties(relative_navigation_stage3_cost_contracts PROPERTIES TIMEOUT 30)
    add_executable(test_relative_navigation_stage4_worker tests/test_relative_navigation_stage4_worker.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_stage4_worker PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_stage4_worker PRIVATE -Wall -Wextra -Werror)
    target_compile_definitions(test_relative_navigation_stage4_worker PRIVATE
        "STAGE4_SOBOL_GRID=\"${CMAKE_SOURCE_DIR}/../docs/testing-baselines/hardware/fusion-shape-sobol-grid-2026-10-19-01.json\""
        "STAGE2_MIXTURE_MOMENT_REPORT=\"${CMAKE_SOURCE_DIR}/../docs/testing-baselines/hardware/fusion-mixture-moment-report-2026-10-19-01.json\""
        "STAGE2_SHAPE_CANDIDATE_REPORT=\"${CMAKE_SOURCE_DIR}/../docs/testing-baselines/hardware/fusion-shape-candidate-report-2026-10-19-01.json\"")
    target_link_libraries(test_relative_navigation_stage4_worker PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_stage4_worker_contracts COMMAND test_relative_navigation_stage4_worker)
    set_tests_properties(relative_navigation_stage4_worker_contracts PROPERTIES TIMEOUT 600)
    add_executable(test_relative_navigation_phase_r_research
        tests/test_relative_navigation_phase_r_research.cpp
        tests/support/relative_navigation_exposure.cpp
        tests/support/relative_navigation_filter.cpp
        src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_phase_r_research PRIVATE
        include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_phase_r_research PRIVATE -Wall -Wextra -Werror)
    target_compile_definitions(test_relative_navigation_phase_r_research PRIVATE
        "STAGE2_SHAPE_CANDIDATE_REPORT=\"${CMAKE_SOURCE_DIR}/../docs/testing-baselines/hardware/fusion-shape-candidate-report-2026-10-19-01.json\""
        "STAGE4_SOBOL_GRID=\"${CMAKE_SOURCE_DIR}/../docs/testing-baselines/hardware/fusion-shape-sobol-grid-2026-10-19-01.json\"")
    target_link_libraries(test_relative_navigation_phase_r_research PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_phase_r_research_contracts
        COMMAND test_relative_navigation_phase_r_research)
    set_tests_properties(relative_navigation_phase_r_research_contracts PROPERTIES TIMEOUT 60)
    add_executable(test_relative_navigation_phase_l_approximate
        tests/test_relative_navigation_phase_l_approximate.cpp
        tests/support/relative_navigation_exposure.cpp
        tests/support/relative_navigation_filter.cpp
        src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_phase_l_approximate PRIVATE
        include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_phase_l_approximate PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_phase_l_approximate PRIVATE nlohmann_json::nlohmann_json)
    add_executable(test_relative_navigation_phase_l_horizon
        tests/test_relative_navigation_phase_l_horizon.cpp)
    target_include_directories(test_relative_navigation_phase_l_horizon PRIVATE
        include ../hexapod-common/include)
    target_compile_options(test_relative_navigation_phase_l_horizon PRIVATE -Wall -Wextra -Werror)
    target_compile_definitions(test_relative_navigation_phase_l_horizon PRIVATE
        "PHASE_L_HORIZON_REPORT=\"${CMAKE_SOURCE_DIR}/../docs/testing-baselines/hardware/fusion-phase-l-horizon-report-2026-10-19-02.json\"")
    target_link_libraries(test_relative_navigation_phase_l_horizon PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_phase_l_horizon_contracts
        COMMAND test_relative_navigation_phase_l_horizon)
    set_tests_properties(relative_navigation_phase_l_horizon_contracts PROPERTIES TIMEOUT 30)
    if(Python3_Interpreter_FOUND)
        add_test(NAME relative_navigation_joint_annealing_runner_contracts
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_relative_navigation_joint_annealing.py)
        set_tests_properties(relative_navigation_joint_annealing_runner_contracts PROPERTIES TIMEOUT 30)
        add_test(NAME relative_navigation_node_marginal_smc_runner_contracts
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_relative_navigation_node_marginal_smc.py)
        set_tests_properties(relative_navigation_node_marginal_smc_runner_contracts PROPERTIES TIMEOUT 30)
        add_test(NAME relative_navigation_fault_path_runner_contracts
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_relative_navigation_fault_paths.py)
        set_tests_properties(relative_navigation_fault_path_runner_contracts PROPERTIES TIMEOUT 30)
        add_test(NAME relative_navigation_shape_screen_contracts
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_relative_navigation_shape_screen.py)
        set_tests_properties(relative_navigation_shape_screen_contracts PROPERTIES TIMEOUT 20)
        add_test(NAME relative_navigation_branch_stage_runner_contracts
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_relative_navigation_branch_stages.py)
        set_tests_properties(relative_navigation_branch_stage_runner_contracts PROPERTIES TIMEOUT 20)
        add_test(NAME relative_navigation_coverage_pilot_contracts
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_relative_navigation_coverage_pilot.py)
        set_tests_properties(relative_navigation_coverage_pilot_contracts PROPERTIES TIMEOUT 20)
        add_test(NAME relative_navigation_temperature_runner_contracts
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_relative_navigation_temperature_bridge.py)
        set_tests_properties(relative_navigation_temperature_runner_contracts PROPERTIES TIMEOUT 20)
        add_test(NAME relative_navigation_tail_pilot_contracts
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_relative_navigation_tail_pilot.py)
        set_tests_properties(relative_navigation_tail_pilot_contracts PROPERTIES TIMEOUT 20)
        add_test(NAME relative_navigation_holdout_runner_contracts
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_relative_navigation_holdout.py)
        set_tests_properties(relative_navigation_holdout_runner_contracts PROPERTIES TIMEOUT 30)
        add_test(NAME relative_navigation_prefix_localization_contracts
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_relative_navigation_prefix_localization.py)
        set_tests_properties(relative_navigation_prefix_localization_contracts PROPERTIES TIMEOUT 30)
        add_test(NAME relative_navigation_rbpf_tools_contracts
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_relative_navigation_rbpf_tools.py)
        set_tests_properties(relative_navigation_rbpf_tools_contracts PROPERTIES TIMEOUT 30)
        add_test(NAME relative_navigation_evidence_pool_contracts
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/run_relative_navigation_evidence_resolution.py --self-test)
        set_tests_properties(relative_navigation_evidence_pool_contracts PROPERTIES TIMEOUT 30)
        add_test(NAME relative_navigation_reference_stream_contracts
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/run_relative_navigation_reference_crosscheck.py --self-test)
        set_tests_properties(relative_navigation_reference_stream_contracts PROPERTIES TIMEOUT 30)
        add_test(NAME relative_navigation_full_history_pg_runner_contracts
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/run_relative_navigation_full_history_pg.py --self-test)
        set_tests_properties(relative_navigation_full_history_pg_runner_contracts PROPERTIES TIMEOUT 30)
        add_test(NAME relative_navigation_full_history_pg_screen_contracts
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/run_relative_navigation_full_history_pg_screen.py --self-test)
        set_tests_properties(relative_navigation_full_history_pg_screen_contracts PROPERTIES TIMEOUT 30)
        add_test(NAME relative_navigation_chronological_pg_runner_contracts
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/run_relative_navigation_chronological_pg.py --self-test)
        set_tests_properties(relative_navigation_chronological_pg_runner_contracts PROPERTIES TIMEOUT 30)
        add_test(NAME relative_navigation_wide_history_pg_runner_contracts
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/run_relative_navigation_wide_history_pg.py --self-test)
        set_tests_properties(relative_navigation_wide_history_pg_runner_contracts PROPERTIES TIMEOUT 30)
        add_test(NAME relative_navigation_wide_history_pg_movement_contracts
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/analyze_relative_navigation_wide_history_pg.py --self-test)
        set_tests_properties(relative_navigation_wide_history_pg_movement_contracts PROPERTIES TIMEOUT 30)
        add_test(NAME relative_navigation_parallel_chain_replay_contracts
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/run_relative_navigation_parallel_chain_replay.py --self-test)
        set_tests_properties(relative_navigation_parallel_chain_replay_contracts PROPERTIES TIMEOUT 30)
        add_test(NAME relative_navigation_joint_root_pg_runner_contracts
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/run_relative_navigation_joint_root_pg.py --self-test)
        set_tests_properties(relative_navigation_joint_root_pg_runner_contracts PROPERTIES TIMEOUT 30)
        add_test(NAME relative_navigation_reference_precision_contracts
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/audit_relative_navigation_reference_precision.py --self-test)
        set_tests_properties(relative_navigation_reference_precision_contracts PROPERTIES TIMEOUT 30)
        add_test(NAME relative_navigation_reference_resolution_runner_contracts
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/run_relative_navigation_reference_resolution.py --self-test)
        set_tests_properties(relative_navigation_reference_resolution_runner_contracts PROPERTIES TIMEOUT 30)
        add_test(NAME relative_navigation_full_path_memo_runner_contracts
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/run_relative_navigation_full_path_memo.py --self-test)
        set_tests_properties(relative_navigation_full_path_memo_runner_contracts PROPERTIES TIMEOUT 30)
    endif()
    add_executable(test_relative_navigation_collapsed_motion tests/test_relative_navigation_collapsed_motion.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_collapsed_motion PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_collapsed_motion PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_collapsed_motion PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME relative_navigation_collapsed_motion_contracts COMMAND test_relative_navigation_collapsed_motion)
    set_tests_properties(relative_navigation_collapsed_motion_contracts PROPERTIES TIMEOUT 120)
    add_test(NAME relative_navigation_frozen_fault_contracts COMMAND test_relative_navigation_collapsed_motion
        --mode frozen-validate --fixture ${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/hardware/fusion-fixed-input-faults-2026-10-17-01.json)
    set_tests_properties(relative_navigation_frozen_fault_contracts PROPERTIES TIMEOUT 120)
    add_test(NAME relative_navigation_learned_input_contracts COMMAND test_relative_navigation_collapsed_motion --mode bank-contracts)
    set_tests_properties(relative_navigation_learned_input_contracts PROPERTIES TIMEOUT 120)
    add_test(NAME relative_navigation_continuous_persistent_coverage COMMAND test_relative_navigation_shared_coverage
        --runs 128 --steps 24 --model continuous-persistent --case continuous_prior_challenge)
    add_test(NAME relative_navigation_continuous_persistent_missing COMMAND test_relative_navigation_shared_coverage
        --runs 128 --steps 24 --model continuous-persistent --case continuous_missing_delayed)
    add_test(NAME relative_navigation_continuous_drift_coverage COMMAND test_relative_navigation_shared_coverage
        --runs 128 --steps 24 --model continuous-drift --case stochastic_input_drift)
    add_test(NAME relative_navigation_continuous_drift_missing COMMAND test_relative_navigation_shared_coverage
        --runs 128 --steps 24 --model continuous-drift --case stochastic_input_drift_missing_delayed)
    set_tests_properties(relative_navigation_continuous_persistent_coverage relative_navigation_continuous_persistent_missing
        relative_navigation_continuous_drift_coverage relative_navigation_continuous_drift_missing PROPERTIES TIMEOUT 900)
    add_test(NAME relative_navigation_domain_safe_persistent COMMAND test_relative_navigation_shared_coverage
        --runs 128 --steps 24 --model continuous-persistent --update domain-safe --case continuous_prior_challenge)
    add_test(NAME relative_navigation_domain_safe_persistent_missing COMMAND test_relative_navigation_shared_coverage
        --runs 128 --steps 24 --model continuous-persistent --update domain-safe --case continuous_missing_delayed)
    add_test(NAME relative_navigation_domain_safe_drift COMMAND test_relative_navigation_shared_coverage
        --runs 128 --steps 24 --model continuous-drift --update domain-safe --case stochastic_input_drift)
    add_test(NAME relative_navigation_domain_safe_drift_missing COMMAND test_relative_navigation_shared_coverage
        --runs 128 --steps 24 --model continuous-drift --update domain-safe --case stochastic_input_drift_missing_delayed)
    set_tests_properties(relative_navigation_domain_safe_persistent relative_navigation_domain_safe_persistent_missing
        relative_navigation_domain_safe_drift relative_navigation_domain_safe_drift_missing PROPERTIES TIMEOUT 1800)
    add_executable(test_relative_navigation_exposure
        tests/test_relative_navigation_exposure.cpp
        tests/support/relative_navigation_exposure.cpp
        tests/support/relative_navigation_filter.cpp
        src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_exposure PRIVATE
        include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_exposure PRIVATE -Wall -Wextra -Werror)
    add_test(NAME relative_navigation_exposure COMMAND test_relative_navigation_exposure)
    set_tests_properties(relative_navigation_exposure PROPERTIES TIMEOUT 180)
    add_executable(test_relative_navigation_flow_parameters
        tests/test_relative_navigation_flow_parameters.cpp
        tests/support/relative_navigation_exposure.cpp
        tests/support/relative_navigation_filter.cpp
        src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_flow_parameters PRIVATE
        include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_flow_parameters PRIVATE -Wall -Wextra -Werror)
    add_test(NAME relative_navigation_flow_parameters COMMAND test_relative_navigation_flow_parameters)
    set_tests_properties(relative_navigation_flow_parameters PROPERTIES TIMEOUT 180)

    # Exact second moments for persistent gain times changing motion. Oracle
    # only: no core/runtime linkage and no new physical sensor authority.
    add_executable(test_relative_navigation_changing_motion
        tests/test_relative_navigation_changing_motion.cpp)
    target_compile_options(test_relative_navigation_changing_motion PRIVATE -Wall -Wextra -Werror)
    add_test(NAME relative_navigation_changing_motion COMMAND test_relative_navigation_changing_motion)
    set_tests_properties(relative_navigation_changing_motion PROPERTIES TIMEOUT 180)
    add_executable(test_relative_navigation_product_exposure
        tests/test_relative_navigation_product_exposure.cpp
        tests/support/relative_navigation_exposure.cpp
        tests/support/relative_navigation_filter.cpp
        src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_product_exposure PRIVATE
        include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_product_exposure PRIVATE -Wall -Wextra -Werror)
    add_test(NAME relative_navigation_product_exposure COMMAND test_relative_navigation_product_exposure)
    set_tests_properties(relative_navigation_product_exposure PROPERTIES TIMEOUT 180)
    add_executable(test_relative_navigation_chronological_replay
        tests/test_relative_navigation_chronological_replay.cpp
        tests/support/relative_navigation_exposure.cpp
        tests/support/relative_navigation_filter.cpp
        src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_chronological_replay PRIVATE
        include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_chronological_replay PRIVATE -Wall -Wextra -Werror)
    add_test(NAME relative_navigation_chronological_replay COMMAND test_relative_navigation_chronological_replay)
    set_tests_properties(relative_navigation_chronological_replay PROPERTIES TIMEOUT 180)
    add_executable(test_relative_navigation_conditional_likelihood
        tests/test_relative_navigation_conditional_likelihood.cpp
        tests/support/relative_navigation_exposure.cpp
        tests/support/relative_navigation_filter.cpp
        src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_conditional_likelihood PRIVATE
        include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_conditional_likelihood PRIVATE -Wall -Wextra -Werror)
    add_test(NAME relative_navigation_conditional_likelihood COMMAND test_relative_navigation_conditional_likelihood)
    set_tests_properties(relative_navigation_conditional_likelihood PROPERTIES TIMEOUT 180)
    add_executable(test_relative_navigation_conditional_trajectory
        tests/test_relative_navigation_conditional_trajectory.cpp
        tests/support/relative_navigation_exposure.cpp
        tests/support/relative_navigation_filter.cpp
        src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_conditional_trajectory PRIVATE
        include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_conditional_trajectory PRIVATE -Wall -Wextra -Werror)
    find_package(Threads REQUIRED)
    target_link_libraries(test_relative_navigation_conditional_trajectory PRIVATE Threads::Threads)
    add_executable(test_observation_worker tests/test_observation_worker.cpp)
    target_include_directories(test_observation_worker PRIVATE include)
    target_compile_options(test_observation_worker PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_observation_worker PRIVATE Threads::Threads)
    add_test(NAME observation_worker COMMAND test_observation_worker)
    set_tests_properties(observation_worker PROPERTIES TIMEOUT 30)
    add_executable(test_observation_session tests/test_observation_session.cpp)
    target_include_directories(test_observation_session PRIVATE include)
    target_compile_options(test_observation_session PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_observation_session PRIVATE Threads::Threads)
    add_test(NAME observation_session COMMAND test_observation_session)
    set_tests_properties(observation_session PROPERTIES TIMEOUT 30)
    add_executable(test_managed_observation_session tests/test_managed_observation_session.cpp)
    target_include_directories(test_managed_observation_session PRIVATE include)
    target_compile_options(test_managed_observation_session PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_managed_observation_session PRIVATE Threads::Threads)
    add_test(NAME managed_observation_session COMMAND test_managed_observation_session)
    set_tests_properties(managed_observation_session PROPERTIES TIMEOUT 60)
    add_executable(test_relative_navigation_managed tests/test_relative_navigation_managed.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp src/kinematics/types.cpp)
    target_include_directories(test_relative_navigation_managed PRIVATE include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_managed PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_relative_navigation_managed PRIVATE Threads::Threads)
    add_test(NAME relative_navigation_managed_replay COMMAND test_relative_navigation_managed)
    set_tests_properties(relative_navigation_managed_replay PROPERTIES TIMEOUT 120)
    add_executable(replay_fusion_shadow tools/replay_fusion_shadow.cpp
        tests/support/relative_navigation_exposure.cpp tests/support/relative_navigation_filter.cpp)
    target_include_directories(replay_fusion_shadow PRIVATE tests)
    target_compile_options(replay_fusion_shadow PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(replay_fusion_shadow PRIVATE hexapod_server_core nlohmann_json::nlohmann_json Threads::Threads)
    add_test(NAME managed_fusion_replay COMMAND replay_fusion_shadow --steps 64 --checkpoint-every 24)
    set_tests_properties(managed_fusion_replay PROPERTIES TIMEOUT 120)
    add_test(NAME managed_fusion_fixture_contract COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_managed_fusion_replay.py $<TARGET_FILE:replay_fusion_shadow>)
    set_tests_properties(managed_fusion_fixture_contract PROPERTIES TIMEOUT 120)
    add_executable(test_observation_session_telemetry tests/test_observation_session_telemetry.cpp)
    target_link_libraries(test_observation_session_telemetry PRIVATE hexapod_server_core Threads::Threads)
    target_compile_options(test_observation_session_telemetry PRIVATE -Wall -Wextra -Werror)
    add_test(NAME observation_session_telemetry COMMAND test_observation_session_telemetry)
    set_tests_properties(observation_session_telemetry PROPERTIES TIMEOUT 30)
    add_test(NAME relative_navigation_shadow_session_recovery
        COMMAND test_relative_navigation_conditional_trajectory --shadow-session-recovery)
    set_tests_properties(relative_navigation_shadow_session_recovery PROPERTIES TIMEOUT 120)
    add_test(NAME relative_navigation_shadow_worker_integration
        COMMAND test_relative_navigation_conditional_trajectory --shadow-worker-integration)
    add_test(NAME relative_navigation_shadow_worker_pressure
        COMMAND test_relative_navigation_conditional_trajectory --shadow-worker-pressure)
    add_test(NAME relative_navigation_shadow_worker_asynchronous
        COMMAND test_relative_navigation_conditional_trajectory --shadow-worker-asynchronous)
    set_tests_properties(relative_navigation_shadow_worker_integration relative_navigation_shadow_worker_pressure
        relative_navigation_shadow_worker_asynchronous PROPERTIES TIMEOUT 60)
    add_test(NAME relative_navigation_shadow_worker_cadence
        COMMAND test_relative_navigation_conditional_trajectory --shadow-worker-cadence)
    add_test(NAME relative_navigation_shadow_worker_streaming
        COMMAND test_relative_navigation_conditional_trajectory --shadow-worker-streaming)
    set_tests_properties(relative_navigation_shadow_worker_cadence relative_navigation_shadow_worker_streaming PROPERTIES TIMEOUT 90)
    add_test(NAME relative_navigation_shadow_worker_outage
        COMMAND test_relative_navigation_conditional_trajectory --shadow-worker-outage)
    add_test(NAME relative_navigation_shadow_worker_sustained_pressure
        COMMAND test_relative_navigation_conditional_trajectory --shadow-worker-sustained-pressure)
    set_tests_properties(relative_navigation_shadow_worker_outage relative_navigation_shadow_worker_sustained_pressure PROPERTIES TIMEOUT 90)
    add_test(NAME relative_navigation_shadow_worker_cache_audit
        COMMAND test_relative_navigation_conditional_trajectory --shadow-worker-cache-audit)
    set_tests_properties(relative_navigation_shadow_worker_cache_audit PROPERTIES TIMEOUT 180)
    add_test(NAME relative_navigation_approximate_workspace_audit
        COMMAND test_relative_navigation_conditional_trajectory --approximate-workspace-audit)
    set_tests_properties(relative_navigation_approximate_workspace_audit PROPERTIES TIMEOUT 180)
    add_test(NAME relative_navigation_shadow_worker_deadline_accounting
        COMMAND test_relative_navigation_conditional_trajectory --shadow-worker-deadline-accounting)
    add_test(NAME relative_navigation_conditional_trajectory COMMAND test_relative_navigation_conditional_trajectory)
    set_tests_properties(relative_navigation_conditional_trajectory PROPERTIES TIMEOUT 300)
    # Audits bounded refusal and all-run accounting. A passing contract test
    # does NOT mean the long-history availability/qualification gate passed.
    add_test(NAME relative_navigation_fault_bound_contracts
        COMMAND test_relative_navigation_conditional_trajectory --state-aware-screen)
    set_tests_properties(relative_navigation_fault_bound_contracts PROPERTIES TIMEOUT 300)
    add_test(NAME relative_navigation_history_search_audit
        COMMAND test_relative_navigation_conditional_trajectory --history-search-audit)
    add_test(NAME relative_navigation_history_search_feasibility
        COMMAND test_relative_navigation_conditional_trajectory --history-feasibility)
    set_tests_properties(relative_navigation_history_search_audit relative_navigation_history_search_feasibility
        PROPERTIES TIMEOUT 180)
    add_test(NAME relative_navigation_certificate_selector_audit
        COMMAND test_relative_navigation_conditional_trajectory --certificate-selector-audit)
    add_test(NAME relative_navigation_certificate_selector_cases
        COMMAND test_relative_navigation_conditional_trajectory --certificate-selector-cases)
    set_tests_properties(relative_navigation_certificate_selector_audit relative_navigation_certificate_selector_cases
        PROPERTIES TIMEOUT 180)
    add_test(NAME relative_navigation_approximate_smoother_audit
        COMMAND test_relative_navigation_conditional_trajectory --approximate-audit)
    add_test(NAME relative_navigation_approximate_smoother_screen
        COMMAND test_relative_navigation_conditional_trajectory --approximate-screen)
    add_test(NAME relative_navigation_approximate_smoother_continuous
        COMMAND test_relative_navigation_conditional_trajectory --approximate-continuous)
    add_test(NAME relative_navigation_approximate_smoother_calibration
        COMMAND test_relative_navigation_conditional_trajectory --approximate-calibration)
    set_tests_properties(relative_navigation_approximate_smoother_audit relative_navigation_approximate_smoother_screen
        relative_navigation_approximate_smoother_continuous PROPERTIES TIMEOUT 180)
    set_tests_properties(relative_navigation_approximate_smoother_calibration PROPERTIES TIMEOUT 300)
    add_executable(test_relative_navigation_bounded_sampling
        tests/test_relative_navigation_bounded_sampling.cpp)
    target_include_directories(test_relative_navigation_bounded_sampling PRIVATE
        include include/kinematics ../hexapod-common/include)
    target_compile_options(test_relative_navigation_bounded_sampling PRIVATE -Wall -Wextra -Werror)
    add_test(NAME relative_navigation_bounded_sampling COMMAND test_relative_navigation_bounded_sampling)
    set_tests_properties(relative_navigation_bounded_sampling PROPERTIES TIMEOUT 300)

    add_executable(test_bridge_link_manager tests/test_bridge_link_manager.cpp)
    target_link_libraries(test_bridge_link_manager PRIVATE hexapod_server_core)
    add_test(NAME bridge_link_manager COMMAND test_bridge_link_manager)

    add_executable(test_bridge_command_api tests/test_bridge_command_api.cpp)
    target_link_libraries(test_bridge_command_api PRIVATE hexapod_server_core)
    add_test(NAME bridge_command_api COMMAND test_bridge_command_api)

    add_executable(test_joint_feedback_estimator tests/test_joint_feedback_estimator.cpp)
    target_link_libraries(test_joint_feedback_estimator PRIVATE hexapod_server_core)
    add_test(NAME joint_feedback_estimator COMMAND test_joint_feedback_estimator)
    add_executable(test_servo_observer tests/test_servo_observer.cpp)
    target_link_libraries(test_servo_observer PRIVATE hexapod_server_core)
    add_test(NAME servo_observer COMMAND test_servo_observer)

    add_executable(test_command_flow_integration tests/test_command_flow_integration.cpp)
    target_link_libraries(test_command_flow_integration PRIVATE hexapod_server_core)
    add_test(NAME command_flow_integration COMMAND test_command_flow_integration)
    
    add_executable(test_loop_executor_timing tests/test_loop_executor_timing.cpp)
    target_link_libraries(test_loop_executor_timing PRIVATE hexapod_server_core)
    add_test(NAME loop_executor_timing COMMAND test_loop_executor_timing)

    set(_HEXAPOD_MANIFEST_TEST_TARGETS
        test_physics_sim_walk_distance
        test_physics_sim_walk_entry_tracking
        test_physics_sim_walk_stability
        test_gravity_feedforward_stand_quiescence
        test_physics_sim_turn_foot_clearance
        test_physics_sim_oblique_walk_clearance
        test_physics_sim_turn_raw_contact_loss
        test_physics_sim_slow_fwd_walk_foot_clearance
        test_physics_sim_wave_slow_walk_foot_clearance
        test_physics_sim_slow_fwd_walk_contact_loss
        test_physics_sim_tripod_support_baseline
        test_physics_sim_nav_waypoints
        test_physics_sim_navigation_acceptance
        test_motion_performance_suite
        test_locomotion_regression_suite
    )
    foreach(_hex_manifest_tgt IN LISTS _HEXAPOD_MANIFEST_TEST_TARGETS)
        target_link_libraries(${_hex_manifest_tgt} PRIVATE hexapod_test_support)
    endforeach()

    option(HEXAPOD_CTEST_USE_LIMITS_MANIFEST "Set HEXAPOD_TEST_LIMITS_MANIFEST for manifest-aware CTests" OFF)
    if(HEXAPOD_CTEST_USE_LIMITS_MANIFEST)
        set(_HEX_CTEST_LIMITS_MANIFEST "${CMAKE_CURRENT_SOURCE_DIR}/../docs/testing-baselines/gates/default-v1.json")
        set(_HEX_MANIFEST_CTEST_NAMES
            physics_feedforward_stand_quiescence
            physics_sim_walk_distance
            physics_sim_walk_entry_tracking
            physics_sim_walk_stability
            physics_sim_turn_foot_clearance
            physics_sim_oblique_walk_clearance
            physics_sim_turn_raw_contact_loss
            physics_sim_slow_fwd_walk_foot_clearance
            physics_sim_wave_slow_walk_foot_clearance
            physics_sim_slow_fwd_walk_contact_loss
            physics_sim_tripod_support_baseline
            physics_sim_nav_waypoints
            physics_sim_navigation_acceptance
            physics_sim_navigation_directional
            motion_performance_suite
            motion_performance_suite_long
            locomotion_regression_suite
            locomotion_regression_suite_stress
            locomotion_regression_suite_long_walk_tilt_safety
        )
        foreach(_hex_ctest_name IN LISTS _HEX_MANIFEST_CTEST_NAMES)
            set_tests_properties(${_hex_ctest_name} PROPERTIES
                ENVIRONMENT "HEXAPOD_TEST_LIMITS_MANIFEST=${_HEX_CTEST_LIMITS_MANIFEST}")
        endforeach()
    endif()
endif()
