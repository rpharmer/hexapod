cmake_minimum_required(VERSION 3.16)

project(hexapod_physics_sim LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(MINPHYS3D_BUILD_DEMO "Build hexapod-physics-sim demo executable" ON)
option(MINPHYS3D_BUILD_TESTS "Build minphys3d test executables" ON)
if(UNIX)
    set(MINPHYS3D_PINOCCHIO_DEFAULT ON)
else()
    set(MINPHYS3D_PINOCCHIO_DEFAULT OFF)
endif()
option(MINPHYS3D_ENABLE_PINOCCHIO
    "Build the Pinocchio whole-body articulated solver" ${MINPHYS3D_PINOCCHIO_DEFAULT})

if(MINPHYS3D_ENABLE_PINOCCHIO)
    file(GLOB MINPHYS3D_LOCAL_PINOCCHIO_PREFIX
        "${CMAKE_CURRENT_SOURCE_DIR}/../.deps/pinocchio/cmeel.prefix"
        "${CMAKE_CURRENT_SOURCE_DIR}/../.deps/pinocchio/lib/python*/site-packages/cmeel.prefix")
    if(MINPHYS3D_LOCAL_PINOCCHIO_PREFIX)
        list(PREPEND CMAKE_PREFIX_PATH ${MINPHYS3D_LOCAL_PINOCCHIO_PREFIX})
    endif()
    find_package(pinocchio 4.1 CONFIG REQUIRED)
    if(pinocchio_VERSION VERSION_LESS 4.1 OR NOT pinocchio_VERSION VERSION_LESS 4.2)
        message(FATAL_ERROR
            "Pinocchio 4.1.x is required (found ${pinocchio_VERSION}). "
            "Run scripts/setup_pinocchio.sh from the repository root.")
    endif()
endif()

if(MINPHYS3D_BUILD_DEMO OR MINPHYS3D_BUILD_TESTS)
    find_package(Threads REQUIRED)
endif()

set(MINPHYS3D_CORE_SOURCES
    src/core/world.cpp
    src/core/world_private_methods.cpp
    src/core/world_broadphase.cpp
    src/core/world_collision.cpp
    src/core/cylinder_contacts.cpp
    src/core/world_solver.cpp
    src/core/broadphase_system.cpp
    src/core/contact_pipeline.cpp
    src/core/constraint_solver.cpp
    src/core/sleep_system.cpp
    src/solver/block2_solver.cpp
    src/solver/block4_solver.cpp
    src/solver/island_ordering.cpp
    src/narrowphase/gjk.cpp
    src/narrowphase/epa.cpp
)

set(MINPHYS3D_INCLUDE_DIRS
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-common/include
)

# Single compilation of shared engine sources; link this into the demo and each test.
# (Listing the same .cpp files on many add_executable() targets is common but recompiles per target.)
if(MINPHYS3D_BUILD_DEMO OR MINPHYS3D_BUILD_TESTS)
    add_library(minphys3d_core STATIC ${MINPHYS3D_CORE_SOURCES})
    target_include_directories(minphys3d_core PUBLIC ${MINPHYS3D_INCLUDE_DIRS})
    if(MSVC)
        target_compile_options(minphys3d_core PRIVATE /W4)
        # Enable architecture-tuned optimisation for Release / RelWithDebInfo. /arch:AVX2 is
        # safe on any x86-64 CPU made in the last decade; drop to /arch:AVX or remove if a
        # Skylake-or-older deployment is required.
        target_compile_options(minphys3d_core PRIVATE
            $<$<CONFIG:Release>:/O2 /arch:AVX2>
            $<$<CONFIG:RelWithDebInfo>:/O2 /arch:AVX2>)
    else()
        target_compile_options(minphys3d_core PRIVATE -Wall -Wextra -pedantic)
        # Enable architecture-tuned optimisation for Release / RelWithDebInfo. We deliberately
        # avoid -ffast-math so the std::isfinite guards in the solver still trip on NaN/Inf.
        # -ffp-contract=off disables FMA contraction; the regression scene suite (notably the
        # `tall stack tower` test) is sensitive to single-bit FMA rounding differences that
        # cascade through PGS iterations into qualitatively different stack stability, so we
        # trade a small amount of arithmetic speed for a stable numerical baseline.
        target_compile_options(minphys3d_core PRIVATE
            $<$<CONFIG:Release>:-O3 -march=native -ffp-contract=off>
            $<$<CONFIG:RelWithDebInfo>:-O3 -march=native -ffp-contract=off>)
    endif()
    if(MINPHYS3D_BUILD_TESTS)
        # Regression tests assert on solver telemetry; keep the definition public so
        # minphys3d_core and linked test executables agree on World's layout.
        target_compile_definitions(minphys3d_core PUBLIC MINPHYS3D_ENABLE_SOLVER_TELEMETRY=1)
    endif()
endif()

if(MINPHYS3D_ENABLE_PINOCCHIO AND (MINPHYS3D_BUILD_DEMO OR MINPHYS3D_BUILD_TESTS))
    add_library(hexapod_pinocchio STATIC src/demo/pinocchio_hexapod.cpp)
    target_include_directories(hexapod_pinocchio PUBLIC ${MINPHYS3D_INCLUDE_DIRS})
    target_compile_definitions(hexapod_pinocchio PUBLIC MINPHYS3D_ENABLE_PINOCCHIO=1)
    target_link_libraries(hexapod_pinocchio PUBLIC minphys3d_core pinocchio::pinocchio)
    if(MSVC)
        target_compile_options(hexapod_pinocchio PRIVATE /W4)
    else()
        # Pinocchio's header-only constraint dispatch is a very large template
        # translation unit. Keep development builds low-memory, but the adapter
        # itself contains the production ABA, Delassus, and ADMM hot paths and
        # therefore must not override an optimized build with -O0.
        target_compile_options(hexapod_pinocchio PRIVATE
            -Wall -Wextra -pedantic -g0 -fno-var-tracking
            $<$<CONFIG:Debug>:-O0>
            $<$<CONFIG:Release>:-O2 -ffp-contract=off>
            $<$<CONFIG:RelWithDebInfo>:-O2 -ffp-contract=off>)
    endif()
endif()

if(MINPHYS3D_BUILD_DEMO)
    add_executable(hexapod-physics-sim
        src/main.cpp
        src/demo/matrix_lidar_sim.cpp
        src/demo/native_sensor_acquisition.cpp
        src/demo/serve_mode.cpp
        src/demo/scenes.cpp
        src/demo/frame_sink.cpp
        src/demo/interactive_presets.cpp
        src/demo/interactive_terminal.cpp
        src/demo/scene_json.cpp
    )
    target_link_libraries(hexapod-physics-sim PRIVATE minphys3d_core Threads::Threads)
    if(MINPHYS3D_ENABLE_PINOCCHIO)
        target_link_libraries(hexapod-physics-sim PRIVATE hexapod_pinocchio)
        target_compile_definitions(hexapod-physics-sim PRIVATE MINPHYS3D_ENABLE_PINOCCHIO=1)
    endif()
    target_include_directories(hexapod-physics-sim PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    if(MSVC)
        target_compile_options(hexapod-physics-sim PRIVATE /W4)
    else()
        target_compile_options(hexapod-physics-sim PRIVATE -Wall -Wextra -pedantic)
    endif()
endif()

if(MINPHYS3D_BUILD_TESTS)
    include(CTest)

    function(add_minphys3d_test target_name test_source)
        add_executable(${target_name} ${test_source})
        target_link_libraries(${target_name} PRIVATE minphys3d_core)
        target_include_directories(${target_name} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
        if(MSVC)
            target_compile_options(${target_name} PRIVATE /W4)
        else()
            target_compile_options(${target_name} PRIVATE -Wall -Wextra -pedantic)
        endif()
        add_test(NAME ${target_name} COMMAND ${target_name})
    endfunction()

    add_minphys3d_test(test_unit_math tests/test_unit_math.cpp)
    if(MINPHYS3D_ENABLE_PINOCCHIO)
        add_executable(test_servo_pd_request tests/test_servo_pd_request.cpp)
        target_include_directories(test_servo_pd_request PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
        add_test(NAME test_servo_pd_request COMMAND test_servo_pd_request)
        add_executable(test_contact_warm_start tests/test_contact_warm_start.cpp)
        target_link_libraries(test_contact_warm_start PRIVATE Eigen3::Eigen)
        target_include_directories(test_contact_warm_start PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
        add_test(NAME test_contact_warm_start COMMAND test_contact_warm_start)
        add_executable(test_pinocchio_link_angular_velocity
            tests/test_pinocchio_link_angular_velocity.cpp
            src/demo/scenes.cpp src/demo/frame_sink.cpp
            ../hexapod-server/src/kinematics/types.cpp)
        add_executable(test_pinocchio_liftoff_probe tests/test_pinocchio_liftoff_probe.cpp
            src/demo/scenes.cpp src/demo/frame_sink.cpp
            ../hexapod-server/src/control/joint_angle_gravity_feedforward.cpp
            ../hexapod-server/src/kinematics/types.cpp)
        add_executable(test_pinocchio_server_gravity tests/test_pinocchio_server_gravity.cpp
            src/demo/scenes.cpp src/demo/frame_sink.cpp
            ../hexapod-server/src/control/joint_angle_gravity_feedforward.cpp
            ../hexapod-server/src/kinematics/types.cpp)
        target_link_libraries(test_pinocchio_server_gravity PRIVATE hexapod_pinocchio)
        target_include_directories(test_pinocchio_server_gravity PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src
            ${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-server/include
            ${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-server/include/control
            ${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-server/include/kinematics)
        target_compile_features(test_pinocchio_server_gravity PRIVATE cxx_std_20)
        add_test(NAME test_pinocchio_server_gravity COMMAND test_pinocchio_server_gravity)
        target_link_libraries(test_pinocchio_liftoff_probe PRIVATE hexapod_pinocchio)
        target_include_directories(test_pinocchio_liftoff_probe PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src
            ${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-server/include
            ${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-server/include/control
            ${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-server/include/kinematics)
        target_compile_features(test_pinocchio_liftoff_probe PRIVATE cxx_std_20)
        target_compile_options(test_pinocchio_liftoff_probe PRIVATE -Wall -Wextra -pedantic)
        add_test(NAME test_pinocchio_liftoff_balance COMMAND test_pinocchio_liftoff_probe)
        add_test(NAME test_pinocchio_liftoff_gravity_bias COMMAND test_pinocchio_liftoff_probe --gravity-bias)
        add_test(NAME test_pinocchio_liftoff_gravity_onset COMMAND test_pinocchio_liftoff_probe --gravity-bias-from-lift)
        add_test(NAME test_pinocchio_liftoff_actuator_stiffness COMMAND test_pinocchio_liftoff_probe --server-actuator-stiffness)
        add_test(NAME test_pinocchio_liftoff_moving_balance COMMAND test_pinocchio_liftoff_probe --moving-balance)
        add_test(NAME test_pinocchio_liftoff_moving_gravity COMMAND test_pinocchio_liftoff_probe --moving-gravity)
        add_test(NAME test_pinocchio_liftoff_moving_lead COMMAND test_pinocchio_liftoff_probe --moving-lead)
        target_link_libraries(test_pinocchio_link_angular_velocity PRIVATE hexapod_pinocchio)
        target_include_directories(test_pinocchio_link_angular_velocity PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/src
            ${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-server/include
            ${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-server/include/kinematics)
        target_compile_options(test_pinocchio_link_angular_velocity PRIVATE -Wall -Wextra -pedantic)
        add_test(NAME test_pinocchio_link_angular_velocity COMMAND test_pinocchio_link_angular_velocity)
        add_executable(test_pinocchio_hexapod_model
            tests/test_pinocchio_hexapod_model.cpp
            src/demo/scenes.cpp
            src/demo/frame_sink.cpp)
        target_link_libraries(test_pinocchio_hexapod_model PRIVATE hexapod_pinocchio)
        target_include_directories(test_pinocchio_hexapod_model PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
        target_compile_options(test_pinocchio_hexapod_model PRIVATE -Wall -Wextra -pedantic)
        add_test(NAME test_pinocchio_hexapod_model COMMAND test_pinocchio_hexapod_model)
        add_executable(export_native_dynamics
            tools/export_native_dynamics.cpp
            src/demo/scenes.cpp
            src/demo/frame_sink.cpp)
        target_link_libraries(export_native_dynamics PRIVATE hexapod_pinocchio)
        target_include_directories(export_native_dynamics PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
        target_compile_options(export_native_dynamics PRIVATE -Wall -Wextra -pedantic)
        set_source_files_properties(tools/export_native_dynamics.cpp PROPERTIES COMPILE_OPTIONS -Werror)
        add_test(NAME native_dynamics_model_export COMMAND export_native_dynamics --self-test)
        find_package(Python3 COMPONENTS Interpreter REQUIRED)
        add_test(NAME native_dynamics_schema_roundtrip COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-server/tools/audit_native_robot_feasibility.py
            --self-test --exporter $<TARGET_FILE:export_native_dynamics>)
        add_executable(capture_native_dynamics_window
            tools/capture_native_dynamics_window.cpp src/demo/scenes.cpp src/demo/frame_sink.cpp)
        target_link_libraries(capture_native_dynamics_window PRIVATE hexapod_pinocchio)
        target_include_directories(capture_native_dynamics_window PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
        target_compile_options(capture_native_dynamics_window PRIVATE -Wall -Wextra -pedantic)
        set_source_files_properties(tools/capture_native_dynamics_window.cpp PROPERTIES COMPILE_OPTIONS -Werror)
        file(SHA256 ${CMAKE_CURRENT_SOURCE_DIR}/src/demo/pinocchio_hexapod.cpp NATIVE_WINDOW_MODEL_HASH)
        set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS src/demo/pinocchio_hexapod.cpp)
        target_compile_definitions(capture_native_dynamics_window PRIVATE NATIVE_WINDOW_MODEL_SHA256="${NATIVE_WINDOW_MODEL_HASH}")
        add_test(NAME native_dynamics_window_roundtrip COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-server/tools/audit_native_dynamics_window.py
            --self-test --capture $<TARGET_FILE:capture_native_dynamics_window>)
        add_test(NAME native_paired_source_roundtrip COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-server/tools/check_native_paired_source.py
            --self-test --capture $<TARGET_FILE:capture_native_dynamics_window>)
        set_tests_properties(native_paired_source_roundtrip PROPERTIES TIMEOUT 180)
        add_executable(test_accepted_substep_journal
            tests/test_accepted_substep_journal.cpp src/demo/scenes.cpp src/demo/frame_sink.cpp)
        target_link_libraries(test_accepted_substep_journal PRIVATE hexapod_pinocchio)
        target_include_directories(test_accepted_substep_journal PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
        target_compile_options(test_accepted_substep_journal PRIVATE -Wall -Wextra -pedantic)
        set_source_files_properties(tests/test_accepted_substep_journal.cpp PROPERTIES COMPILE_OPTIONS -Werror)
        add_test(NAME native_accepted_substep_journal COMMAND test_accepted_substep_journal)
        add_test(NAME native_committed_substep_pairing_roundtrip COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-server/tests/test_native_accepted_substeps.py
            --capture $<TARGET_FILE:capture_native_dynamics_window>)
        set_tests_properties(native_committed_substep_pairing_roundtrip PROPERTIES TIMEOUT 180)
        add_test(NAME native_committed_mechanics_roundtrip COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-server/tests/test_native_committed_mechanics.py
            --capture $<TARGET_FILE:capture_native_dynamics_window>
            --model-exporter $<TARGET_FILE:export_native_dynamics>)
        set_tests_properties(native_committed_mechanics_roundtrip PROPERTIES TIMEOUT 180)
        add_executable(replay_exchange_cutpoint
            tests/replay_exchange_cutpoint.cpp
            src/demo/scenes.cpp
            src/demo/frame_sink.cpp)
        target_link_libraries(replay_exchange_cutpoint PRIVATE hexapod_pinocchio)
        target_include_directories(replay_exchange_cutpoint PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
        target_compile_options(replay_exchange_cutpoint PRIVATE -Wall -Wextra -pedantic)
        add_executable(test_pinocchio_p0_p1
            tests/test_pinocchio_p0_p1.cpp
            src/demo/scenes.cpp
            src/demo/frame_sink.cpp)
        target_link_libraries(test_pinocchio_p0_p1 PRIVATE hexapod_pinocchio)
        target_include_directories(test_pinocchio_p0_p1 PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
        target_compile_options(test_pinocchio_p0_p1 PRIVATE -Wall -Wextra -pedantic)
        target_compile_definitions(test_pinocchio_p0_p1 PRIVATE
            HEXAPOD_P0_STAND_CUTPOINT_ISOLATED_TURN="${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/p0-stand-cutpoint-isolated-turn-v1.json"
            HEXAPOD_P0_COMMAND_STREAM_ISOLATED_TURN="${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/p0-command-stream-isolated-turn-v1.json"
            HEXAPOD_P3_SEQ_HISTORY_FIXTURE="${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/p3-seq-first-trip-history.json"
            HEXAPOD_NEAR_CAP_HISTORY_FIXTURE="${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/sl-abort-near-cap-history-v1.json"
            HEXAPOD_DEFAULT_STRAIGHT_HISTORY_FIXTURE="${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/sl-abort-default-straight-history-v1.json")
        add_executable(test_p5_turn_entry_identity
            tests/test_p5_turn_entry_identity.cpp
            src/demo/scenes.cpp
            src/demo/frame_sink.cpp)
        target_link_libraries(test_p5_turn_entry_identity PRIVATE hexapod_pinocchio)
        target_include_directories(test_p5_turn_entry_identity PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
        target_compile_options(test_p5_turn_entry_identity PRIVATE -Wall -Wextra -pedantic)
        target_compile_definitions(test_p5_turn_entry_identity PRIVATE
            HEXAPOD_P5_TURN_ENTRY_CUTPOINT_ISOLATED="${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/p5-turn-entry-cutpoint-isolated-v1.json"
            HEXAPOD_P5_TURN_ENTRY_CUTPOINT_SEQUENTIAL="${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/p5-turn-entry-cutpoint-sequential-v1.json")
        add_test(NAME test_p5_turn_entry_identity COMMAND test_p5_turn_entry_identity)

        add_executable(test_pinocchio_p3_implicit_damping
            tests/test_pinocchio_p3_implicit_damping.cpp
            src/demo/scenes.cpp
            src/demo/frame_sink.cpp)
        target_link_libraries(test_pinocchio_p3_implicit_damping PRIVATE hexapod_pinocchio)
        target_include_directories(test_pinocchio_p3_implicit_damping PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
        target_compile_options(test_pinocchio_p3_implicit_damping PRIVATE -Wall -Wextra -pedantic)
        target_compile_definitions(test_pinocchio_p3_implicit_damping PRIVATE
            HEXAPOD_P3_ABA_OVER_FIXTURE="${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/p0-first-trip-buffer-sequential.json"
            HEXAPOD_P3_SEQ_ABA_OVER_FIXTURE="${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/p3-seq-first-trip-buffer.json"
            HEXAPOD_P3_NEAR_CAP_FIXTURE="${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/sl-abort-near-cap-v1.json")
        add_test(NAME test_pinocchio_p3_implicit_damping COMMAND test_pinocchio_p3_implicit_damping)
        add_test(
            NAME test_pinocchio_hexapod_model_preconditioned
            COMMAND test_pinocchio_hexapod_model
        )
        set_tests_properties(
            test_pinocchio_hexapod_model_preconditioned
            PROPERTIES ENVIRONMENT "HEXAPOD_PINOCCHIO_CONTACT_PRECONDITION=1"
        )
        find_package(Python3 COMPONENTS Interpreter QUIET)
        if(Python3_Interpreter_FOUND)
            add_test(
                NAME test_pinocchio_coupled_speed_predictor
                COMMAND ${Python3_EXECUTABLE}
                    "${CMAKE_CURRENT_SOURCE_DIR}/../tools/test_coupled_speed_predictor.py"
            )
            add_test(
                NAME test_pinocchio_speed_limit_kinematics_audit
                COMMAND ${Python3_EXECUTABLE}
                    "${CMAKE_CURRENT_SOURCE_DIR}/../tools/audit_speed_limit_kinematics.py"
                    "${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/speed-limit-governed-kinematics-v1.json"
            )
            add_test(
                NAME test_pinocchio_near_cap_tibia_knockout
                COMMAND ${Python3_EXECUTABLE}
                    "${CMAKE_CURRENT_SOURCE_DIR}/../tools/test_near_cap_tibia_knockout.py"
            )
            add_test(
                NAME test_pinocchio_pitch_reversal_response
                COMMAND ${Python3_EXECUTABLE}
                    "${CMAKE_CURRENT_SOURCE_DIR}/../tools/test_speed_limit_kinematics.py"
            )
        endif()
        if(Python3_Interpreter_FOUND
           AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../tools/contact_snapshot_audit.py"
           AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/reverse-failure-v1.json"
           AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/turn-failure-v2.json"
           AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/reverse-failure-v3.json"
           AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/forward-failure-v1.json")
            add_test(
                NAME test_pinocchio_contact_snapshot_audit
                COMMAND ${Python3_EXECUTABLE}
                    "${CMAKE_CURRENT_SOURCE_DIR}/../tools/contact_snapshot_audit.py"
                    "${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/reverse-failure-v1.json"
                    "${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/turn-failure-v2.json"
                    "${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/reverse-failure-v3.json"
                    "${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/forward-failure-v1.json"
            )
            add_test(
                NAME test_pinocchio_contact_basis_census
                COMMAND ${Python3_EXECUTABLE}
                    "${CMAKE_CURRENT_SOURCE_DIR}/../tools/contact_basis_census.py"
                    "${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/reverse-failure-v1.json"
                    "${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/turn-failure-v2.json"
                    "${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/reverse-failure-v3.json"
                    "${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/forward-failure-v1.json"
            )
            add_test(
                NAME test_pinocchio_compliant_contact_sweep
                COMMAND ${Python3_EXECUTABLE}
                    "${CMAKE_CURRENT_SOURCE_DIR}/../tools/compliant_contact_sweep.py"
                    "${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/reverse-failure-v1.json"
                    "${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/turn-failure-v2.json"
                    "${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/reverse-failure-v3.json"
                    "${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/forward-failure-v1.json"
            )
            add_test(
                NAME test_pinocchio_contact_snapshot_negative_cases
                COMMAND ${Python3_EXECUTABLE}
                    "${CMAKE_CURRENT_SOURCE_DIR}/../tools/contact_snapshot_negative_tests.py"
                    "${CMAKE_CURRENT_SOURCE_DIR}/../docs/contact-snapshots/reverse-failure-v1.json"
            )
        endif()
    endif()
    add_minphys3d_test(test_articulation tests/test_articulation.cpp)
    add_minphys3d_test(test_regression_step tests/test_regression_step.cpp)
    add_minphys3d_test(test_broadphase_dynamic_tree tests/test_broadphase_dynamic_tree.cpp)
    add_minphys3d_test(regression_scene_suite tests/regression_scene_suite.cpp)
    add_minphys3d_test(test_convex_dispatch_equivalence tests/test_convex_dispatch_equivalence.cpp)
    add_minphys3d_test(test_gjk_regression tests/test_gjk_regression.cpp)
    add_minphys3d_test(test_block2_solver tests/test_block2_solver.cpp)
    add_minphys3d_test(test_block4_solver tests/test_block4_solver.cpp)
    add_minphys3d_test(test_island_ordering tests/test_island_ordering.cpp)
    add_minphys3d_test(test_joint_creation_refactor tests/test_joint_creation_refactor.cpp)
    add_minphys3d_test(test_compound_shapes tests/test_compound_shapes.cpp)
    add_minphys3d_test(test_cylinder_collision tests/test_cylinder_collision.cpp)
    add_minphys3d_test(test_terrain_patch tests/test_terrain_patch.cpp)
    add_minphys3d_test(test_sonar_geometry tests/test_sonar_geometry.cpp)
    target_sources(test_sonar_geometry PRIVATE src/demo/matrix_lidar_sim.cpp)
    target_include_directories(test_sonar_geometry PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    add_minphys3d_test(test_optical_flow_geometry tests/test_optical_flow_geometry.cpp)
    target_sources(test_optical_flow_geometry PRIVATE src/demo/matrix_lidar_sim.cpp)
    target_include_directories(test_optical_flow_geometry PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    add_minphys3d_test(test_native_sensor_acquisition tests/test_native_sensor_acquisition.cpp)
    target_sources(test_native_sensor_acquisition PRIVATE src/demo/matrix_lidar_sim.cpp src/demo/native_sensor_acquisition.cpp)
    target_include_directories(test_native_sensor_acquisition PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    add_minphys3d_test(test_terrain_scroll tests/test_terrain_scroll.cpp)
    add_minphys3d_test(test_minphys_viz_protocol tests/test_minphys_viz_protocol.cpp)
    add_minphys3d_test(test_udp_static_refresh tests/test_udp_static_refresh.cpp)
    target_sources(test_udp_static_refresh PRIVATE src/demo/frame_sink.cpp)
add_minphys3d_test(test_servo_joint_target tests/test_servo_joint_target.cpp)
add_minphys3d_test(test_servo_chain_stability tests/test_servo_chain_stability.cpp)
add_minphys3d_test(test_servo_stability_regression tests/test_servo_stability_regression.cpp)
add_minphys3d_test(test_servo_regression_matrix tests/test_servo_regression_matrix.cpp)
add_minphys3d_test(test_hexapod_live tests/test_hexapod_live.cpp)
add_minphys3d_test(test_hexapod_live_pose_hold tests/test_hexapod_live_pose_hold.cpp)
add_minphys3d_test(test_hexapod_geometry_alignment tests/test_hexapod_geometry_alignment.cpp)
add_executable(test_hexapod_initial_layout_matches_server
    tests/test_hexapod_initial_layout_matches_server.cpp
    ../hexapod-server/src/kinematics/types.cpp)
target_link_libraries(test_hexapod_initial_layout_matches_server PRIVATE minphys3d_core)
target_include_directories(test_hexapod_initial_layout_matches_server PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-server/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-server/include/kinematics)
if(MSVC)
    target_compile_options(test_hexapod_initial_layout_matches_server PRIVATE /W4)
else()
    target_compile_options(test_hexapod_initial_layout_matches_server PRIVATE -Wall -Wextra -pedantic)
endif()
add_test(NAME test_hexapod_initial_layout_matches_server
    COMMAND test_hexapod_initial_layout_matches_server)
add_executable(test_gravity_feedforward_model_consistency
    tests/test_gravity_feedforward_model_consistency.cpp
    ../hexapod-server/src/control/joint_angle_gravity_feedforward.cpp
    ../hexapod-server/src/kinematics/types.cpp)
target_include_directories(test_gravity_feedforward_model_consistency PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-server/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-server/include/control
    ${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-server/include/kinematics
    ${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-common/include)
target_compile_features(test_gravity_feedforward_model_consistency PRIVATE cxx_std_20)
if(MSVC)
    target_compile_options(test_gravity_feedforward_model_consistency PRIVATE /W4)
else()
    target_compile_options(test_gravity_feedforward_model_consistency PRIVATE -Wall -Wextra -pedantic)
endif()
add_test(NAME test_gravity_feedforward_model_consistency COMMAND test_gravity_feedforward_model_consistency)
add_minphys3d_test(test_hexapod_planted_foot_drift tests/test_hexapod_planted_foot_drift.cpp)
add_minphys3d_test(test_hexapod_zero_g tests/test_hexapod_zero_g.cpp)
add_minphys3d_test(test_hexapod_freefall_no_support tests/test_hexapod_freefall_no_support.cpp)
add_minphys3d_test(test_servo_torque_saturation_matches_inertia tests/test_servo_torque_saturation_matches_inertia.cpp)
add_minphys3d_test(test_servo_stall_under_overload tests/test_servo_stall_under_overload.cpp)
add_minphys3d_test(test_servo_chain_vertical_lift_under_gravity tests/test_servo_chain_vertical_lift_under_gravity.cpp)
add_minphys3d_test(test_hexapod_pose_hold_with_payload tests/test_hexapod_pose_hold_with_payload.cpp)
add_minphys3d_test(test_constraint_solver_extreme_mass_ratio_stress tests/test_constraint_solver_extreme_mass_ratio_stress.cpp)
add_minphys3d_test(test_articulation_impulse_response_decay tests/test_articulation_impulse_response_decay.cpp)
add_minphys3d_test(test_world_step_determinism tests/test_world_step_determinism.cpp)
add_minphys3d_test(test_hexapod_stand_quiescence tests/test_hexapod_stand_quiescence.cpp)
add_minphys3d_test(test_hexapod_substep_convergence tests/test_hexapod_substep_convergence.cpp)
add_minphys3d_test(test_zero_gravity_energy_conservation tests/test_zero_gravity_energy_conservation.cpp)
add_minphys3d_test(test_single_leg_pd_response tests/test_single_leg_pd_response.cpp)
add_minphys3d_test(test_single_leg_pd_oscillation_sweep tests/test_single_leg_pd_oscillation_sweep.cpp)
add_minphys3d_test(test_servo_classical_pd_invariant tests/test_servo_classical_pd_invariant.cpp)
set_tests_properties(
    test_hexapod_stand_quiescence
    test_hexapod_substep_convergence
    PROPERTIES
    LABELS "physics-long"
    TIMEOUT 60)
set_tests_properties(
    test_hexapod_pose_hold_with_payload
    test_constraint_solver_extreme_mass_ratio_stress
    test_articulation_impulse_response_decay
    PROPERTIES
    LABELS "physics-long"
    TIMEOUT 45)
add_executable(test_hexapod_server_alignment_zero_g
    tests/test_hexapod_server_alignment_zero_g.cpp
    ../hexapod-server/src/kinematics/types.cpp)
target_link_libraries(test_hexapod_server_alignment_zero_g PRIVATE minphys3d_core)
target_include_directories(test_hexapod_server_alignment_zero_g PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-server/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-server/include/kinematics)
if(MSVC)
    target_compile_options(test_hexapod_server_alignment_zero_g PRIVATE /W4)
else()
    target_compile_options(test_hexapod_server_alignment_zero_g PRIVATE -Wall -Wextra -pedantic)
endif()
add_test(NAME test_hexapod_server_alignment_zero_g COMMAND test_hexapod_server_alignment_zero_g)
add_minphys3d_test(hex_diag tests/hex_diag.cpp)

    execute_process(
        COMMAND git rev-parse --short HEAD
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
        OUTPUT_VARIABLE MPH3D_STABILITY_GIT_SHORT
        OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_QUIET
    )
    if(MPH3D_STABILITY_GIT_SHORT STREQUAL "")
        set(MPH3D_STABILITY_GIT_SHORT "unknown")
    endif()
    file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/stability_git.inc
        "\"${MPH3D_STABILITY_GIT_SHORT}\"\n")

    add_executable(record_hexapod_stability tests/record_hexapod_stability.cpp)
    target_link_libraries(record_hexapod_stability PRIVATE minphys3d_core)
    target_include_directories(record_hexapod_stability PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
        ${CMAKE_CURRENT_BINARY_DIR})
    if(MSVC)
        target_compile_options(record_hexapod_stability PRIVATE /W4)
    else()
        target_compile_options(record_hexapod_stability PRIVATE -Wall -Wextra -pedantic)
    endif()

    add_executable(sweep_hexapod_knobs tests/sweep_hexapod_knobs.cpp)
    target_link_libraries(sweep_hexapod_knobs PRIVATE minphys3d_core)
    target_include_directories(sweep_hexapod_knobs PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    if(MSVC)
        target_compile_options(sweep_hexapod_knobs PRIVATE /W4)
    else()
        target_compile_options(sweep_hexapod_knobs PRIVATE -Wall -Wextra -pedantic)
    endif()

    add_executable(compare_servo_stride_long tests/compare_servo_stride_long.cpp)
    target_link_libraries(compare_servo_stride_long PRIVATE minphys3d_core)
    target_include_directories(compare_servo_stride_long PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    if(MSVC)
        target_compile_options(compare_servo_stride_long PRIVATE /W4)
    else()
        target_compile_options(compare_servo_stride_long PRIVATE -Wall -Wextra -pedantic)
    endif()

    add_executable(world_resource_profile_oneoff profiling/world_resource_profile_oneoff.cpp)
    target_link_libraries(world_resource_profile_oneoff PRIVATE minphys3d_core)
    target_include_directories(world_resource_profile_oneoff PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    if(MSVC)
        target_compile_options(world_resource_profile_oneoff PRIVATE /W4)
    else()
        target_compile_options(world_resource_profile_oneoff PRIVATE -Wall -Wextra -pedantic)
    endif()

    add_executable(test_servo_visual_presets_json
        tests/test_servo_visual_presets_json.cpp
        src/demo/scene_json.cpp
        src/demo/frame_sink.cpp)
    target_link_libraries(test_servo_visual_presets_json PRIVATE minphys3d_core)
    target_include_directories(test_servo_visual_presets_json PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    if(MSVC)
        target_compile_options(test_servo_visual_presets_json PRIVATE /W4)
    else()
        target_compile_options(test_servo_visual_presets_json PRIVATE -Wall -Wextra -pedantic)
    endif()
    add_test(NAME test_servo_visual_presets_json COMMAND test_servo_visual_presets_json)

    add_executable(test_terrain_patch_scene_json
        tests/test_terrain_patch_scene_json.cpp
        src/demo/scene_json.cpp
        src/demo/frame_sink.cpp)
    target_link_libraries(test_terrain_patch_scene_json PRIVATE minphys3d_core)
    target_include_directories(test_terrain_patch_scene_json PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    if(MSVC)
        target_compile_options(test_terrain_patch_scene_json PRIVATE /W4)
    else()
        target_compile_options(test_terrain_patch_scene_json PRIVATE -Wall -Wextra -pedantic)
    endif()
    add_test(NAME test_terrain_patch_scene_json COMMAND test_terrain_patch_scene_json)

    add_minphys3d_test(test_process_resource_monitoring tests/test_process_resource_monitoring.cpp)
    add_minphys3d_test(test_world_resource_monitoring tests/test_world_resource_monitoring.cpp)
    add_minphys3d_test(test_world_topology_snapshot tests/test_world_topology_snapshot.cpp)

    add_executable(test_serve_ipc tests/test_serve_ipc.cpp)
    target_include_directories(test_serve_ipc PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-common/include)
    if(MSVC)
        target_compile_options(test_serve_ipc PRIVATE /W4)
    else()
        target_compile_options(test_serve_ipc PRIVATE -Wall -Wextra -pedantic)
    endif()
    add_test(NAME test_serve_ipc COMMAND test_serve_ipc $<TARGET_FILE:hexapod-physics-sim>)
    find_package(Python3 COMPONENTS Interpreter REQUIRED)
    add_test(NAME test_sonar_sim_ipc COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_sonar_sim_ipc.py $<TARGET_FILE:hexapod-physics-sim>)
    set_tests_properties(test_sonar_sim_ipc PROPERTIES TIMEOUT 15)
    add_test(NAME test_optical_flow_sim_ipc COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_optical_flow_sim_ipc.py $<TARGET_FILE:hexapod-physics-sim>)
    set_tests_properties(test_optical_flow_sim_ipc PROPERTIES TIMEOUT 15)

    add_executable(test_serve_ipc_preview tests/test_serve_ipc_preview.cpp)
    target_include_directories(test_serve_ipc_preview PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-common/include)
    target_link_libraries(test_serve_ipc_preview PRIVATE Threads::Threads)
    if(MSVC)
        target_compile_options(test_serve_ipc_preview PRIVATE /W4)
    else()
        target_compile_options(test_serve_ipc_preview PRIVATE -Wall -Wextra -pedantic)
    endif()
    add_test(NAME test_serve_ipc_preview COMMAND test_serve_ipc_preview $<TARGET_FILE:hexapod-physics-sim>)

    add_minphys3d_test(test_serve_preview_async tests/test_serve_preview_async.cpp)
    target_link_libraries(test_serve_preview_async PRIVATE Threads::Threads)

    add_executable(test_state_correction_protocol tests/test_state_correction_protocol.cpp)
    target_include_directories(test_state_correction_protocol PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-common/include)
    if(MSVC)
        target_compile_options(test_state_correction_protocol PRIVATE /W4)
    else()
        target_compile_options(test_state_correction_protocol PRIVATE -Wall -Wextra -pedantic)
    endif()
    add_test(NAME test_state_correction_protocol COMMAND test_state_correction_protocol)

    add_executable(test_imu_kinematics tests/test_imu_kinematics.cpp)
    target_include_directories(test_imu_kinematics PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-common/include)
    add_test(NAME test_imu_kinematics COMMAND test_imu_kinematics)
endif()
