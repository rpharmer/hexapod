cmake_minimum_required(VERSION 3.16)
project(hexapod_pi_bridge LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(OpenSSL REQUIRED)
find_package(Threads REQUIRED)
add_executable(hexapod-pi-bridge
    src/main.cpp src/async_outbound_queue.cpp src/async_target_scheduler.cpp
    src/async_usb_work_coordinator.cpp ../hexapod-common/bridge_session.cpp
    ../hexapod-common/async_link_protocol.cpp ../hexapod-common/framing.cpp)
target_include_directories(hexapod-pi-bridge PRIVATE include ../hexapod-common/include)
target_link_libraries(hexapod-pi-bridge PRIVATE OpenSSL::SSL OpenSSL::Crypto)
target_compile_options(hexapod-pi-bridge PRIVATE -Wall -Wextra -Werror)
install(TARGETS hexapod-pi-bridge RUNTIME DESTINATION bin)
# Credential checker only; installation never issues keys or activates a service.
install(PROGRAMS deploy/credentials.py DESTINATION libexec/hexapod-bridge)

# Standalone observer: Linux GPIO character-device v2 ABI, no actuator linkage.
add_library(hcsr04_observation STATIC src/hcsr04.cpp)
target_include_directories(hcsr04_observation PUBLIC include ../hexapod-common/include)
target_compile_options(hcsr04_observation PRIVATE -Wall -Wextra -Werror)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    add_library(sensor_capture STATIC src/sensor_capture.cpp)
    target_include_directories(sensor_capture PUBLIC include)
    target_link_libraries(sensor_capture PUBLIC OpenSSL::Crypto)
    target_compile_options(sensor_capture PRIVATE -Wall -Wextra -Werror)
    add_library(yahboom_observation STATIC src/yahboom_observation.cpp)
    target_include_directories(yahboom_observation PUBLIC include ../hexapod-common/include)
    target_compile_options(yahboom_observation PRIVATE -Wall -Wextra -Werror)
    add_executable(hexapod-yahboom src/yahboom_linux.cpp)
    target_link_libraries(hexapod-yahboom PRIVATE yahboom_observation sensor_capture OpenSSL::SSL OpenSSL::Crypto Threads::Threads)
    target_compile_options(hexapod-yahboom PRIVATE -Wall -Wextra -Werror)
    install(TARGETS hexapod-yahboom RUNTIME DESTINATION bin)
    # Explicit bench writer; the ordinary producer remains receive-only.
    add_library(yahboom_configuration STATIC src/yahboom_configuration_linux.cpp)
    target_link_libraries(yahboom_configuration PUBLIC yahboom_observation sensor_capture OpenSSL::Crypto)
    target_compile_options(yahboom_configuration PRIVATE -Wall -Wextra -Werror)
    add_executable(hexapod-yahboom-rate src/yahboom_rate_linux.cpp)
    target_link_libraries(hexapod-yahboom-rate PRIVATE yahboom_configuration)
    target_compile_options(hexapod-yahboom-rate PRIVATE -Wall -Wextra -Werror)
    install(TARGETS hexapod-yahboom-rate RUNTIME DESTINATION bin)
    add_executable(hexapod-yahboom-config src/yahboom_config_main.cpp)
    target_link_libraries(hexapod-yahboom-config PRIVATE yahboom_configuration)
    target_compile_options(hexapod-yahboom-config PRIVATE -Wall -Wextra -Werror)
    install(TARGETS hexapod-yahboom-config RUNTIME DESTINATION bin)
    # Procedure/command preview only: deliberately not linked to serial transport.
    add_executable(hexapod-yahboom-calibration-plan src/yahboom_calibration_plan.cpp)
    target_include_directories(hexapod-yahboom-calibration-plan PRIVATE include)
    target_compile_options(hexapod-yahboom-calibration-plan PRIVATE -Wall -Wextra -Werror)
    install(TARGETS hexapod-yahboom-calibration-plan RUNTIME DESTINATION bin)
    add_library(mtf02p_observation STATIC src/mtf02p_observation.cpp)
    target_include_directories(mtf02p_observation PUBLIC include ../hexapod-common/include)
    target_compile_options(mtf02p_observation PRIVATE -Wall -Wextra -Werror)
    add_executable(hexapod-mtf02p src/mtf02p_linux.cpp)
    target_link_libraries(hexapod-mtf02p PRIVATE mtf02p_observation sensor_capture OpenSSL::SSL OpenSSL::Crypto Threads::Threads)
    target_compile_options(hexapod-mtf02p PRIVATE -Wall -Wextra -Werror)
    install(TARGETS hexapod-mtf02p RUNTIME DESTINATION bin)
    add_executable(hexapod-sensor-replay src/sensor_replay.cpp)
    target_link_libraries(hexapod-sensor-replay PRIVATE sensor_capture yahboom_observation mtf02p_observation)
    target_compile_options(hexapod-sensor-replay PRIVATE -Wall -Wextra -Werror)
    install(TARGETS hexapod-sensor-replay RUNTIME DESTINATION bin)
    install(FILES deploy/hexapod-body-imu.service deploy/hexapod-body-imu-firewall.service
        deploy/body-imu.env.example deploy/body-imu-firewall.nft.example
        deploy/hexapod-optical-flow.service deploy/hexapod-optical-flow-firewall.service
        deploy/optical-flow.env.example deploy/optical-flow-firewall.nft.example
        DESTINATION share/hexapod-sensors)
    add_library(sonar_tls_service STATIC src/sonar_tls_service.cpp)
    target_include_directories(sonar_tls_service PUBLIC include ../hexapod-common/include)
    target_link_libraries(sonar_tls_service PUBLIC OpenSSL::SSL OpenSSL::Crypto Threads::Threads)
    target_compile_options(sonar_tls_service PRIVATE -Wall -Wextra -Werror)
    add_executable(hexapod-hcsr04 src/hcsr04_linux.cpp)
    target_link_libraries(hexapod-hcsr04 PRIVATE hcsr04_observation sonar_tls_service)
    target_compile_options(hexapod-hcsr04 PRIVATE -Wall -Wextra -Werror)
    install(TARGETS hexapod-hcsr04 RUNTIME DESTINATION bin)
    install(FILES deploy/hexapod-sonar.service deploy/hexapod-sonar-firewall.service
        deploy/sonar.env.example deploy/sonar-firewall.nft.example
        DESTINATION share/hexapod-sonar)
endif()

include(CTest)
if(BUILD_TESTING)
    add_executable(test_wifi_ap_policy ../scripts/wifi_ap_control.cpp)
    if(MSVC)
        target_compile_options(test_wifi_ap_policy PRIVATE /W4 /WX)
    else()
        target_compile_options(test_wifi_ap_policy PRIVATE -Wall -Wextra -Werror)
    endif()
    if(WIN32)
        target_link_libraries(test_wifi_ap_policy PRIVATE Wlanapi Ole32)
    endif()
    add_test(NAME wifi_ap_policy COMMAND test_wifi_ap_policy --self-test)
    add_executable(test_hcsr04 tests/test_hcsr04.cpp)
    target_link_libraries(test_hcsr04 PRIVATE hcsr04_observation)
    target_compile_options(test_hcsr04 PRIVATE -Wall -Wextra -Werror)
    add_test(NAME hcsr04_observation COMMAND test_hcsr04)
    add_executable(test_sonar_observation tests/test_sonar_observation.cpp)
    target_link_libraries(test_sonar_observation PRIVATE hcsr04_observation)
    target_compile_options(test_sonar_observation PRIVATE -Wall -Wextra -Werror)
    add_test(NAME sonar_observation_protocol COMMAND test_sonar_observation)
    add_executable(test_sonar_sim_protocol tests/test_sonar_sim_protocol.cpp)
    target_link_libraries(test_sonar_sim_protocol PRIVATE hcsr04_observation)
    target_compile_options(test_sonar_sim_protocol PRIVATE -Wall -Wextra -Werror)
    add_test(NAME sonar_sim_protocol COMMAND test_sonar_sim_protocol)
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
        add_executable(test_body_imu_observation tests/test_body_imu_observation.cpp)
        target_link_libraries(test_body_imu_observation PRIVATE yahboom_observation)
        target_compile_options(test_body_imu_observation PRIVATE -Wall -Wextra -Werror)
        add_test(NAME body_imu_observation COMMAND test_body_imu_observation)
        add_executable(test_yahboom_rate_audit tests/test_yahboom_rate_audit.cpp)
        target_link_libraries(test_yahboom_rate_audit PRIVATE yahboom_observation)
        target_compile_options(test_yahboom_rate_audit PRIVATE -Wall -Wextra -Werror)
        add_test(NAME yahboom_rate_statistics COMMAND test_yahboom_rate_audit)
        add_executable(test_yahboom_configuration tests/test_yahboom_configuration.cpp)
        target_link_libraries(test_yahboom_configuration PRIVATE yahboom_observation sensor_capture)
        target_compile_options(test_yahboom_configuration PRIVATE -Wall -Wextra -Werror)
        add_test(NAME yahboom_configuration_contract COMMAND test_yahboom_configuration)
        add_executable(test_yahboom_calibration_plan tests/test_yahboom_calibration_plan.cpp)
        target_include_directories(test_yahboom_calibration_plan PRIVATE include)
        target_compile_options(test_yahboom_calibration_plan PRIVATE -Wall -Wextra -Werror)
        add_test(NAME yahboom_calibration_plan_contract COMMAND test_yahboom_calibration_plan)
        add_test(NAME body_imu_dry_run COMMAND hexapod-yahboom)
        set_tests_properties(body_imu_dry_run PROPERTIES PASS_REGULAR_EXPRESSION "\"hardware_opened\":false")
        add_test(NAME body_imu_requires_confirmation COMMAND hexapod-yahboom --serve)
        set_tests_properties(body_imu_requires_confirmation PROPERTIES WILL_FAIL TRUE)
        add_executable(test_optical_flow_observation tests/test_optical_flow_observation.cpp)
        target_link_libraries(test_optical_flow_observation PRIVATE mtf02p_observation)
        target_compile_options(test_optical_flow_observation PRIVATE -Wall -Wextra -Werror)
        add_test(NAME optical_flow_observation COMMAND test_optical_flow_observation)
        add_test(NAME optical_flow_dry_run COMMAND hexapod-mtf02p)
        set_tests_properties(optical_flow_dry_run PROPERTIES PASS_REGULAR_EXPRESSION "\"hardware_opened\":false")
        add_test(NAME optical_flow_requires_confirmation COMMAND hexapod-mtf02p --serve)
        set_tests_properties(optical_flow_requires_confirmation PROPERTIES WILL_FAIL TRUE)
        add_test(NAME hcsr04_dry_run COMMAND hexapod-hcsr04)
        set_tests_properties(hcsr04_dry_run PROPERTIES PASS_REGULAR_EXPRESSION "\"hardware_opened\":false")
        add_test(NAME hcsr04_capture_requires_confirmation COMMAND hexapod-hcsr04 --capture)
        set_tests_properties(hcsr04_capture_requires_confirmation PROPERTIES WILL_FAIL TRUE)
        add_test(NAME hcsr04_idle_requires_confirmation COMMAND hexapod-hcsr04 --idle-check)
        set_tests_properties(hcsr04_idle_requires_confirmation PROPERTIES WILL_FAIL TRUE)
    endif()
    add_executable(test_async_state_timing tests/test_async_state_timing.cpp)
    target_include_directories(test_async_state_timing PRIVATE include)
    target_compile_options(test_async_state_timing PRIVATE -Wall -Wextra -Werror)
    add_test(NAME async_state_timing COMMAND test_async_state_timing)
    add_executable(test_async_outbound_queue
        tests/test_async_outbound_queue.cpp src/async_outbound_queue.cpp)
    target_include_directories(test_async_outbound_queue PRIVATE include)
    target_compile_options(test_async_outbound_queue PRIVATE -Wall -Wextra -Werror)
    add_test(NAME async_outbound_queue COMMAND test_async_outbound_queue)
    add_executable(test_async_link_contract
        tests/test_async_link_contract.cpp
        src/async_target_scheduler.cpp
        ../hexapod-common/async_link_protocol.cpp
        ../hexapod-common/async_state_mailbox.cpp
        ../hexapod-common/framing.cpp)
    target_include_directories(test_async_link_contract PRIVATE
        include ../hexapod-common/include)
    target_compile_options(test_async_link_contract PRIVATE -Wall -Wextra -Werror)
    add_test(NAME async_link_contract COMMAND test_async_link_contract)
    add_executable(test_async_target_scheduler
        tests/test_async_target_scheduler.cpp src/async_target_scheduler.cpp
        ../hexapod-common/async_link_protocol.cpp ../hexapod-common/framing.cpp)
    target_include_directories(test_async_target_scheduler PRIVATE
        include ../hexapod-common/include)
    target_compile_options(test_async_target_scheduler PRIVATE -Wall -Wextra -Werror)
    add_test(NAME async_target_scheduler COMMAND test_async_target_scheduler)
    add_executable(test_async_usb_work_coordinator
        tests/test_async_usb_work_coordinator.cpp
        src/async_usb_work_coordinator.cpp
        src/async_target_scheduler.cpp
        ../hexapod-common/async_link_protocol.cpp ../hexapod-common/framing.cpp)
    target_include_directories(test_async_usb_work_coordinator PRIVATE
        include ../hexapod-common/include)
    target_compile_options(test_async_usb_work_coordinator PRIVATE -Wall -Wextra -Werror)
    add_test(NAME async_usb_work_coordinator COMMAND test_async_usb_work_coordinator)
    add_executable(test_bridge_session
        ../hexapod-common/tests/test_bridge_session.cpp
        ../hexapod-common/bridge_session.cpp ../hexapod-common/framing.cpp)
    target_include_directories(test_bridge_session PRIVATE ../hexapod-common/include)
    target_compile_options(test_bridge_session PRIVATE -Wall -Wextra -Werror)
    add_test(NAME bridge_session COMMAND test_bridge_session)
    find_package(Python3 REQUIRED COMPONENTS Interpreter)
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
        add_test(NAME yahboom_rate_trial COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_yahboom_rate_trial.py
            $<TARGET_FILE:hexapod-yahboom-rate> $<TARGET_FILE:hexapod-sensor-replay>)
        set_tests_properties(yahboom_rate_trial PROPERTIES TIMEOUT 45)
        add_test(NAME yahboom_configuration_trial COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_yahboom_configuration.py
            $<TARGET_FILE:hexapod-yahboom-config> $<TARGET_FILE:hexapod-yahboom-rate> $<TARGET_FILE:hexapod-sensor-replay>)
        set_tests_properties(yahboom_configuration_trial PROPERTIES TIMEOUT 45)
        add_test(NAME yahboom_calibration_plan_cli COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_yahboom_calibration_plan.py $<TARGET_FILE:hexapod-yahboom-calibration-plan>)
    endif()
    add_test(NAME main_hub_guard COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_main_hub_guard.py)
    add_test(NAME clock_pair_bench COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_measure_clock_pair.py)
    add_test(NAME yahboom_imu_decoder COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_yahboom_imu.py)
    add_test(NAME yahboom_receipt_profile COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_yahboom_receipt_profile.py)
    add_test(NAME mtf02p_decoder COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_mtf02p.py)
    add_test(NAME mtf02p_msp_decoder COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_mtf02p_msp.py)
    add_test(NAME mtf02p_capture_analysis COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_mtf02p_capture_analysis.py)
    add_test(NAME mtf02p_range_shadow COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_mtf02p_range_shadow.py)
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
        add_test(NAME mtf02p_reader COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_mtf02p_reader.py)
        set_tests_properties(mtf02p_reader PROPERTIES TIMEOUT 10)
        add_test(NAME mtf02p_settings_query COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_mtf02p_settings_query.py)
        set_tests_properties(mtf02p_settings_query PROPERTIES TIMEOUT 15)
        add_test(NAME mtf02p_gpio_preflight COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_mtf02p_gpio_preflight.py)
        add_test(NAME pico_contacts_rail_off COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_pico_contacts_rail_off.py)
        add_test(NAME pico_adc_mux_rail_off COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_pico_adc_mux_rail_off.py)
        add_test(NAME pico_relay_only_supported COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_relay_only_supported.py)
        add_test(NAME pico_bench_single_servo_supported COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_bench_single_servo_supported.py)
        add_test(NAME pico_bench_servo_pair_supported COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_bench_servo_pair_supported.py)
        add_test(NAME pico_bench_neutral_stance_supported COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_bench_neutral_stance_supported.py)
        add_test(NAME pico_neutral_local_cues COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_neutral_bench_cues.py)
        add_test(NAME servo_power_capture_analysis COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_servo_power_capture_analysis.py)
        add_test(NAME pi_bridge_deployment_package COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_deployment_package.py
            $<TARGET_FILE:hexapod-pi-bridge>)
        add_test(NAME sonar_service_package COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_sonar_service_package.py)
        # Disposable 3072-bit CA/leaf generation is slower on Raspberry Pi.
        set_tests_properties(pi_bridge_deployment_package PROPERTIES TIMEOUT 120)
        add_test(NAME yahboom_imu_reader COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_imu_reader.py)
        set_tests_properties(yahboom_imu_reader PROPERTIES TIMEOUT 30)
        add_test(NAME imu_observation COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_imu_observation.py)
        set_tests_properties(imu_observation PROPERTIES TIMEOUT 40)
    endif()
    find_program(OPENSSL_EXECUTABLE openssl)
    add_test(NAME native_sensor_package COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_native_sensor_package.py ${CMAKE_CURRENT_BINARY_DIR})
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
        add_test(NAME native_sensor_capture_replay COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_sensor_capture.py
            $<TARGET_FILE:hexapod-yahboom> $<TARGET_FILE:hexapod-mtf02p> $<TARGET_FILE:hexapod-sensor-replay>)
        set_tests_properties(native_sensor_capture_replay PROPERTIES TIMEOUT 30)
    endif()
    if(NOT OPENSSL_EXECUTABLE)
        message(FATAL_ERROR "openssl CLI is required for TLS integration tests")
    endif()
    add_test(NAME pi_bridge_tls_usb COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_bridge.py
        $<TARGET_FILE:hexapod-pi-bridge> ${OPENSSL_EXECUTABLE})
    set_tests_properties(pi_bridge_tls_usb PROPERTIES TIMEOUT 40)
    add_test(NAME pi_bridge_async_readonly COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_async_readonly.py
        $<TARGET_FILE:hexapod-pi-bridge> ${OPENSSL_EXECUTABLE})
    set_tests_properties(pi_bridge_async_readonly PROPERTIES TIMEOUT 40)
    add_test(NAME pi_bridge_async_drive_pseudo_usb COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_async_drive.py
        $<TARGET_FILE:hexapod-pi-bridge> ${OPENSSL_EXECUTABLE})
    set_tests_properties(pi_bridge_async_drive_pseudo_usb PROPERTIES TIMEOUT 40)
    add_test(NAME pi_bridge_async_drive_faults COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_async_drive_faults.py
        $<TARGET_FILE:hexapod-pi-bridge> ${OPENSSL_EXECUTABLE})
    set_tests_properties(pi_bridge_async_drive_faults PROPERTIES TIMEOUT 30)
    set(HEXAPOD_SERVER_TEST_BIN
        "${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-server/build-tests/hexapod-server")
    set(HEXAPOD_SERVER_ADAPTER_TEST_BIN
        "${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-server/build-tests/test_async_drive_bridge")
    set(HEXAPOD_RAIL_OFF_PROBE_BIN
        "${CMAKE_CURRENT_SOURCE_DIR}/../hexapod-server/build-tests/probe_async_link_rail_off")
    if(EXISTS "${HEXAPOD_RAIL_OFF_PROBE_BIN}")
        add_test(NAME pi_bridge_rail_off_probe COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_async_rail_off_probe.py
            $<TARGET_FILE:hexapod-pi-bridge> ${HEXAPOD_RAIL_OFF_PROBE_BIN} ${OPENSSL_EXECUTABLE})
        set_tests_properties(pi_bridge_rail_off_probe PROPERTIES TIMEOUT 30)
    endif()
    if(EXISTS "${HEXAPOD_SERVER_ADAPTER_TEST_BIN}")
        add_test(NAME pi_bridge_async_adapter_end_to_end COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_async_drive_end_to_end.py
            $<TARGET_FILE:hexapod-pi-bridge> ${HEXAPOD_SERVER_ADAPTER_TEST_BIN}
            ${OPENSSL_EXECUTABLE})
        set_tests_properties(pi_bridge_async_adapter_end_to_end PROPERTIES TIMEOUT 30)
    endif()
    if(EXISTS "${HEXAPOD_SERVER_TEST_BIN}")
        add_test(NAME pi_bridge_async_app_end_to_end COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_async_drive_app_end_to_end.py
            $<TARGET_FILE:hexapod-pi-bridge> ${HEXAPOD_SERVER_TEST_BIN}
            ${OPENSSL_EXECUTABLE})
        set_tests_properties(pi_bridge_async_app_end_to_end PROPERTIES TIMEOUT 30)
        add_test(NAME pi_bridge_async_app_fault_soak COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_async_drive_app_end_to_end.py
            $<TARGET_FILE:hexapod-pi-bridge> ${HEXAPOD_SERVER_TEST_BIN}
            ${OPENSSL_EXECUTABLE} --drop-pico-target-reply-after 60)
        set_tests_properties(pi_bridge_async_app_fault_soak PROPERTIES TIMEOUT 30)
    endif()
endif()
