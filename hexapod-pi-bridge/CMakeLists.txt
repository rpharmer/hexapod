cmake_minimum_required(VERSION 3.16)
project(hexapod_pi_bridge LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(OpenSSL REQUIRED)
add_executable(hexapod-pi-bridge
    src/main.cpp ../hexapod-common/bridge_session.cpp ../hexapod-common/framing.cpp)
target_include_directories(hexapod-pi-bridge PRIVATE ../hexapod-common/include)
target_link_libraries(hexapod-pi-bridge PRIVATE OpenSSL::SSL OpenSSL::Crypto)
target_compile_options(hexapod-pi-bridge PRIVATE -Wall -Wextra -Werror)
install(TARGETS hexapod-pi-bridge RUNTIME DESTINATION bin)

include(CTest)
if(BUILD_TESTING)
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
endif()
