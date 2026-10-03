cmake_minimum_required(VERSION 3.16)
project(hexapod_pi_bridge LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(OpenSSL REQUIRED)
add_executable(hexapod-pi-bridge
    src/main.cpp src/async_outbound_queue.cpp src/async_target_scheduler.cpp
    src/async_usb_work_coordinator.cpp ../hexapod-common/bridge_session.cpp
    ../hexapod-common/async_link_protocol.cpp ../hexapod-common/framing.cpp)
target_include_directories(hexapod-pi-bridge PRIVATE include ../hexapod-common/include)
target_link_libraries(hexapod-pi-bridge PRIVATE OpenSSL::SSL OpenSSL::Crypto)
target_compile_options(hexapod-pi-bridge PRIVATE -Wall -Wextra -Werror)
install(TARGETS hexapod-pi-bridge RUNTIME DESTINATION bin)

include(CTest)
if(BUILD_TESTING)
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
    add_test(NAME yahboom_imu_decoder COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_yahboom_imu.py)
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
        add_test(NAME yahboom_imu_reader COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_imu_reader.py)
        set_tests_properties(yahboom_imu_reader PROPERTIES TIMEOUT 30)
        add_test(NAME imu_observation COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_imu_observation.py)
        set_tests_properties(imu_observation PROPERTIES TIMEOUT 40)
    endif()
    find_program(OPENSSL_EXECUTABLE openssl)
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
