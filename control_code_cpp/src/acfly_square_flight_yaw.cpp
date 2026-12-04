#include "acfly_square_flight_yaw.hpp"

#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>

using acfly::KeyboardInterrupt;
using acfly::clear_interrupt;
using acfly::format_str;
using acfly::init_console_utf8;
using acfly::install_ctrl_c_handler;

namespace {

struct Args {
    std::string connect = "tcp:127.0.0.1:9010";
    int baud = 115200;
    double alt = 5.0;
    double side = 5.0;
    double hover = 2.0;
    double yaw_tol = 8.0;
    bool skip_mode = false;
};

void print_help(const char* prog) {
    std::cout
        << "用法: " << prog << " [选项]\n\n"
        << "ACFly MAVLink 任务 2：起飞 5m -> 前/右/后/左各飞 5m（机头始终朝向航线方向）-> 自动降落\n\n"
        << "选项:\n"
        << "  --connect <地址>  MAVLink 连接地址，默认 tcp:127.0.0.1:9010（FlightSim TCP 转发）；直连串口可填 COM6\n"
        << "  --baud <波特率>   串口波特率（仅直连 COM 口时生效，默认 115200）\n"
        << "  --alt <米>        起飞与巡航高度（单位：米，默认 5.0）\n"
        << "  --side <米>       正方形每条边的飞行距离（单位：米，默认 5.0）\n"
        << "  --hover <秒>      起飞到位后及降落前的稳机悬停时间（单位：秒，默认 2.0）\n"
        << "  --yaw-tol <度>    拐点原地转向时，判定机头已对准航线的角度容差（单位：度，默认 8.0）\n"
        << "  --skip-mode       跳过自动切入 OFFBOARD 模式步骤\n"
        << "  -h, --help        显示本帮助信息\n";
}

bool match_value_option(
    int& i,
    int argc,
    char* argv[],
    const std::string& opt_name,
    std::string& out_value) {
    const std::string arg = argv[i];
    if (arg == opt_name) {
        if (i + 1 >= argc) {
            throw std::invalid_argument("参数缺少取值: " + opt_name);
        }
        out_value = argv[++i];
        return true;
    }
    const std::string prefix = opt_name + "=";
    if (arg.rfind(prefix, 0) == 0) {
        out_value = arg.substr(prefix.size());
        return true;
    }
    return false;
}

}  // namespace

Args parse_args(int argc, char* argv[]) {
    Args args;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        std::string val;
        if (arg == "-h" || arg == "--help") {
            print_help(argv[0]);
            std::exit(0);
        } else if (match_value_option(i, argc, argv, "--connect", val)) {
            args.connect = val;
        } else if (match_value_option(i, argc, argv, "--baud", val)) {
            args.baud = std::stoi(val);
        } else if (match_value_option(i, argc, argv, "--alt", val)) {
            args.alt = std::stod(val);
        } else if (match_value_option(i, argc, argv, "--side", val)) {
            args.side = std::stod(val);
        } else if (match_value_option(i, argc, argv, "--hover", val)) {
            args.hover = std::stod(val);
        } else if (match_value_option(i, argc, argv, "--yaw-tol", val)) {
            args.yaw_tol = std::stod(val);
        } else if (arg == "--skip-mode") {
            args.skip_mode = true;
        } else {
            throw std::invalid_argument("未知命令行参数: " + arg);
        }
    }
    return args;
}

int main(int argc, char* argv[]) {
    init_console_utf8();
    install_ctrl_c_handler();

    Args args;
    try {
        args = parse_args(argc, argv);
    } catch (const std::exception& exc) {
        std::cerr << "[参数错误] " << exc.what() << "\n";
        print_help(argv[0]);
        return 2;
    }

    HeadingSquareFlightController ctrl(args.connect, args.baud);
    int exit_code = 0;

    try {
        ctrl.connect(15.0);
        std::cout << "==================================================================" << std::endl;
        std::cout << format_str(
                         "任务 2 开始：起飞 %.1fm -> 前/右/后/左各飞 %.1fm（机头始终朝向航线方向）-> 自动降落",
                         args.alt,
                         args.side)
                  << std::endl;
        std::cout << "连接地址：" << args.connect << std::endl;
        std::cout << "提示：随时按 Ctrl+C 可触发紧急降落！" << std::endl;
        std::cout << "==================================================================" << std::endl;

        run_heading_square_mission(
            ctrl,
            args.alt,
            args.side,
            args.hover,
            args.yaw_tol,
            args.skip_mode);
        std::cout << "[完成] 任务 2（机头朝向航线的正方形飞行）全部执行完毕！" << std::endl;
    } catch (const KeyboardInterrupt&) {
        clear_interrupt();
        std::cout << "\n[中断] 检测到 Ctrl+C，正在发送紧急降落指令 MAV_CMD_NAV_LAND ..." << std::endl;
        if (ctrl.master != nullptr) {
            try {
                ctrl.land_command();
            } catch (const std::exception& exc) {
                std::cout << "[警告] 发送紧急降落指令失败: " << exc.what() << std::endl;
            }
        }
    } catch (const std::exception& exc) {
        std::cout << "[异常] " << exc.what() << std::endl;
        exit_code = 1;
    }

    ctrl.close();
    return exit_code;
}
