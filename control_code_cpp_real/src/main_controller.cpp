/**
 * ACFly 实机统一主控程序 (acfly_main)
 * ====================================
 * 通过调用封装好的飞行功能与任务函数（acfly_missions.hpp / acfly_flight.hpp），
 * 统一调度执行全部实机任务；后续新增自定义飞行任务时，只需按顺序组合调用
 * FlightActionRunner 的原子动作函数即可：
 *   - flight.wait_offboard_and_arm(...)
 *   - flight.takeoff(...)
 *   - flight.hover_home(...) / flight.hover_rel(...)
 *   - flight.rotate_at_rel(...)
 *   - flight.fly_to_rel(...)
 *   - flight.land(...)
 *
 * 用法示例：
 *   ./build/acfly_main --task telemetry
 *   ./build/acfly_main --task takeoff_land --alt 1.0 --hover 3.0
 *   ./build/acfly_main --task forward_1m   --alt 1.0 --forward 1.0
 *   ./build/acfly_main --task square       --alt 1.0 --side 1.0
 *   ./build/acfly_main --task square_yaw   --alt 1.0 --side 1.0 --yaw-rate 0.45
 *   ./build/acfly_main --task square --help    # 查看某个任务的具体选项
 */

#include "acfly_missions.hpp"

#include <iostream>
#include <string>
#include <vector>

namespace {

void print_main_help(const char* prog) {
    std::cout
        << "用法:\n"
        << "  " << prog << " --task <任务名> [任务选项...]\n"
        << "  " << prog << " <任务名> [任务选项...]\n\n"
        << "ACFly 室内实机统一主控程序（通过调用封装好的飞行功能函数完成任务）\n\n"
        << "可选任务 (<任务名>):\n"
        << "  telemetry      拆桨遥测诊断（只读监看串口、MicoVio 与 OFFBOARD 拨杆）\n"
        << "  takeoff_land   自动起降（0x0DF8 锁XY起飞 -> 悬停 -> AUTO.LAND 降落）\n"
        << "  forward_1m     沿机头前飞 1m（0x0DF8 锁XY起飞 -> 平滑前飞 -> AUTO.LAND 降落）\n"
        << "  square         任务 1：正方形平移航线（机头保持初始朝向）\n"
        << "  square_yaw     任务 2：正方形机头转向航线（4 段 0x0DF8 直飞 + 顶点 0x05F8 闭环原地转向）\n\n"
        << "说明:\n"
        << "  - 查看指定任务的全部可用参数，请运行: " << prog << " --task <任务名> --help\n"
        << "  - 5 个独立示例程序（acfly_telemetry_check / acfly_takeoff_land / acfly_forward_1m /\n"
        << "    acfly_square_flight / acfly_square_flight_yaw）位于 build/ 下，可直接按命令运行。\n";
}

}  // namespace

int main(int argc, char* argv[]) {
    acfly::init_console_utf8();

    std::string task;
    std::vector<char*> forwarded_argv;
    forwarded_argv.reserve(static_cast<size_t>(argc));

    std::string sub_prog_name;

    // 1. 提取任务名（支持 "--task <名>" 或位置参数 "<名>"），其余选项原样透传给子任务 CLI
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (task.empty() && (arg == "-h" || arg == "--help")) {
            print_main_help(argv[0]);
            return 0;
        }
        std::string val;
        if (task.empty() && match_value_option(i, argc, argv, "--task", val)) {
            task = val;
            continue;
        }
        if (task.empty() && !arg.empty() && arg[0] != '-') {
            task = arg;
            continue;
        }
        forwarded_argv.push_back(argv[i]);
    }

    if (task.empty()) {
        acfly::log_error("参数错误: 未指定任务名，请通过 --task <任务名> 指定要执行的任务");
        print_main_help(argv[0]);
        return 2;
    }

    // 2. 重组 argv[0]，使子任务 --help 打印完整的 "acfly_main --task <任务名>" 用法提示
    sub_prog_name = std::string(argv[0]) + " --task " + task;
    forwarded_argv.insert(forwarded_argv.begin(), sub_prog_name.data());
    const int sub_argc = static_cast<int>(forwarded_argv.size());
    char** sub_argv = forwarded_argv.data();

    // 3. 按任务名分发调用封装好的任务入口函数
    if (task == "telemetry" || task == "telemetry_check") {
        return run_telemetry_check_cli(sub_argc, sub_argv);
    }
    if (task == "takeoff_land") {
        return run_takeoff_land_cli(sub_argc, sub_argv);
    }
    if (task == "forward_1m" || task == "forward") {
        return run_forward_1m_cli(sub_argc, sub_argv);
    }
    if (task == "square" || task == "square_flight") {
        return run_square_flight_cli(sub_argc, sub_argv);
    }
    if (task == "square_yaw" || task == "square_flight_yaw") {
        return run_square_flight_yaw_cli(sub_argc, sub_argv);
    }

    acfly::log_error("参数错误: 未知任务名 " + task);
    print_main_help(argv[0]);
    return 2;
}
