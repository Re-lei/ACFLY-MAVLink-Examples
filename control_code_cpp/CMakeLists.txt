cmake_minimum_required(VERSION 3.16)
project(acfly_cpp LANGUAGES CXX)

if(NOT WIN32)
    message(FATAL_ERROR "当前 TCP/UDP/COM 传输层基于 Windows Winsock 与 Win32 串口 API")
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(MAVLINK_DIR "${CMAKE_CURRENT_SOURCE_DIR}/generated/mavlink" CACHE PATH "Generated MAVLink 2.0 C headers directory")
if(NOT EXISTS "${MAVLINK_DIR}/acfly/mavlink.h")
    message(FATAL_ERROR "未找到 MAVLink 头文件: ${MAVLINK_DIR}/acfly/mavlink.h，请先生成协议头文件或通过 -DMAVLINK_DIR=... 指定路径")
endif()

# 底层传输静态库（3 个飞行控制器模块均位于 include/*.hpp 中，以 Header-Only 方式内联）
add_library(acfly_mavlink STATIC
    src/mavlink_link.cpp
)

target_include_directories(acfly_mavlink
    PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}/include"
)
target_include_directories(acfly_mavlink
    SYSTEM PUBLIC
        "${MAVLINK_DIR}"
)

target_link_libraries(acfly_mavlink PUBLIC ws2_32)

if(MSVC)
    target_compile_options(acfly_mavlink PUBLIC /utf-8)
endif()

# 3 个飞行控制可执行程序
add_executable(acfly_takeoff_land src/acfly_takeoff_land.cpp)
target_link_libraries(acfly_takeoff_land PRIVATE acfly_mavlink)

add_executable(acfly_square_flight src/acfly_square_flight.cpp)
target_link_libraries(acfly_square_flight PRIVATE acfly_mavlink)

add_executable(acfly_square_flight_yaw src/acfly_square_flight_yaw.cpp)
target_link_libraries(acfly_square_flight_yaw PRIVATE acfly_mavlink)

include(CTest)
if(BUILD_TESTING AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_acfly_cpp.cpp")
    add_executable(test_acfly_cpp tests/test_acfly_cpp.cpp)
    target_link_libraries(test_acfly_cpp PRIVATE acfly_mavlink)
    add_test(NAME test_acfly_cpp COMMAND test_acfly_cpp)
endif()
