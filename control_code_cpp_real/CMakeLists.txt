cmake_minimum_required(VERSION 3.16)
project(acfly_cpp_real LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# 优先读取本目录下的 generated/mavlink，也可通过 -DMAVLINK_DIR=... 指定路径
set(DEFAULT_MAVLINK_DIR "${CMAKE_CURRENT_SOURCE_DIR}/generated/mavlink")
if(NOT EXISTS "${DEFAULT_MAVLINK_DIR}/acfly/mavlink.h" AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../control_code_cpp/generated/mavlink/acfly/mavlink.h")
    set(DEFAULT_MAVLINK_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../control_code_cpp/generated/mavlink")
endif()

set(MAVLINK_DIR "${DEFAULT_MAVLINK_DIR}" CACHE PATH "Generated MAVLink 2.0 C headers directory")
if(NOT EXISTS "${MAVLINK_DIR}/acfly/mavlink.h")
    message(FATAL_ERROR "未找到 MAVLink 头文件: ${MAVLINK_DIR}/acfly/mavlink.h，请先生成 ACFly MAVLink 2.0 C 头文件到 generated/mavlink，或通过 -DMAVLINK_DIR=... 指定路径")
endif()

message(STATUS "Using MAVLink headers: ${MAVLINK_DIR}")

find_package(Threads REQUIRED)

# 核心飞行功能静态库（通信遥测 + 飞行控制/50Hz 原子动作 + 任务/参数层）
add_library(acfly_flight_core STATIC
    src/mavlink_link.cpp
    src/acfly_flight.cpp
    src/acfly_missions.cpp
)

target_include_directories(acfly_flight_core
    PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}/include"
)
target_include_directories(acfly_flight_core
    SYSTEM PUBLIC
        "${MAVLINK_DIR}"
)

target_link_libraries(acfly_flight_core PUBLIC Threads::Threads)

if(WIN32)
    target_link_libraries(acfly_flight_core PUBLIC ws2_32)
endif()

if(MSVC)
    target_compile_options(acfly_flight_core PUBLIC /utf-8 /W4)
else()
    target_compile_options(acfly_flight_core PUBLIC -Wall -Wextra -Wpedantic)
endif()

# 统一主控程序：通过 --task <任务名> 调用封装好的飞行与任务函数
add_executable(acfly_main src/main_controller.cpp)
target_link_libraries(acfly_main PRIVATE acfly_flight_core)

# 5 个独立可执行程序入口（位于 example/ 目录，与 acfly_main 共享同一套核心库）
# 1. 拆桨遥测诊断工具（只读监看，不解锁、不发送控制指令）
add_executable(acfly_telemetry_check example/acfly_telemetry_check.cpp)
target_link_libraries(acfly_telemetry_check PRIVATE acfly_flight_core)

# 2. 室内实机自动起降程序
add_executable(acfly_takeoff_land example/acfly_takeoff_land.cpp)
target_link_libraries(acfly_takeoff_land PRIVATE acfly_flight_core)

# 3. 室内实机任务 1：正方形平移航线（机头保持初始朝向）
add_executable(acfly_square_flight example/acfly_square_flight.cpp)
target_link_libraries(acfly_square_flight PRIVATE acfly_flight_core)

# 4. 室内实机任务 2：正方形机头转向航线（4 段 0x0DF8 直飞 + 顶点 0x05F8 闭环原地转向）
add_executable(acfly_square_flight_yaw example/acfly_square_flight_yaw.cpp)
target_link_libraries(acfly_square_flight_yaw PRIVATE acfly_flight_core)

# 5. 室内实机任务 3：起飞 -> 沿机头前飞 1m -> 自动降落
add_executable(acfly_forward_1m example/acfly_forward_1m.cpp)
target_link_libraries(acfly_forward_1m PRIVATE acfly_flight_core)
