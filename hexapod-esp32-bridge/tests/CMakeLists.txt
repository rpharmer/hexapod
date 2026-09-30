cmake_minimum_required(VERSION 3.16)
project(hexapod_esp32_bridge_host_tests LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
enable_testing()

add_executable(test_bridge_session
    ../../hexapod-common/tests/test_bridge_session.cpp
    ../../hexapod-common/bridge_session.cpp
    ../../hexapod-common/framing.cpp)
target_include_directories(test_bridge_session PRIVATE
    ../main ../../hexapod-common/include)
target_compile_options(test_bridge_session PRIVATE -Wall -Wextra -Werror)
add_test(NAME bridge_session COMMAND test_bridge_session)
