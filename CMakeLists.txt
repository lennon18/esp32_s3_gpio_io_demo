cmake_minimum_required(VERSION 3.20)

project(Robot_Control LANGUAGES CXX)

add_executable(Robot_Control
    main.cpp
    udp_server.cpp
    tcp_server.cpp
    json_protocol.cpp
    robot_manager.cpp
)

target_compile_features(Robot_Control PRIVATE cxx_std_17)

target_compile_definitions(Robot_Control PRIVATE
    WIN32_LEAN_AND_MEAN
    NOMINMAX
    _WIN32_WINNT=0x0601
)

target_link_libraries(Robot_Control PRIVATE ws2_32)

if(MSVC)
    target_compile_options(Robot_Control PRIVATE /W4 /permissive-)
else()
    target_compile_options(Robot_Control PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(MINGW)
    target_link_options(Robot_Control PRIVATE
        -static
        -static-libgcc
        -static-libstdc++
    )
endif()
