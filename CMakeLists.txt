cmake_minimum_required(VERSION 3.20)

project(Robot_Control LANGUAGES CXX)

include(CTest)

add_library(robot_control_core STATIC
    auth_crypto.cpp
    udp_server.cpp
    tcp_server.cpp
    json_protocol.cpp
    robot_manager.cpp
)

target_compile_features(robot_control_core PUBLIC cxx_std_17)
target_include_directories(robot_control_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)
target_compile_definitions(robot_control_core PUBLIC
    WIN32_LEAN_AND_MEAN
    NOMINMAX
    _WIN32_WINNT=0x0601
)
target_link_libraries(robot_control_core PUBLIC ws2_32 bcrypt)

add_executable(Robot_Control main.cpp)
target_link_libraries(Robot_Control PRIVATE robot_control_core)

function(enable_project_warnings target)
    if(MSVC)
        target_compile_options(${target} PRIVATE /W4 /permissive-)
    else()
        target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endfunction()

enable_project_warnings(robot_control_core)
enable_project_warnings(Robot_Control)

if(MINGW)
    target_link_options(Robot_Control PRIVATE
        -static
        -static-libgcc
        -static-libstdc++
    )
endif()

if(BUILD_TESTING)
    add_executable(json_protocol_tests
        json_protocol_tests.cpp
        json_protocol.cpp
    )
    target_compile_features(json_protocol_tests PRIVATE cxx_std_17)
    enable_project_warnings(json_protocol_tests)
    add_test(NAME json_protocol_tests COMMAND json_protocol_tests)

    add_executable(robot_manager_tests robot_manager_tests.cpp)
    target_link_libraries(robot_manager_tests PRIVATE robot_control_core)
    enable_project_warnings(robot_manager_tests)
    add_test(NAME robot_manager_tests COMMAND robot_manager_tests)
endif()
