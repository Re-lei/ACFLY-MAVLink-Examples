#include "acfly_takeoff_land.hpp"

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
    double hover = 5.0;
    bool skip_mode = false;
};

void print_help(const char* prog) {
    std::cout
        << "用法: " << prog << " [选项]\n\n"
        << "ACFly MAVLink 起飞至 5 米高空并自动降落控制程序\n\n"
        << "选项:\n"
        << "  --connect <地址>  MAVLink 连接地址，默认 tcp:127.0.0.1:9010（FlightSim TCP 转发）；直连串口可填 COM6\n"
        << "  --baud <波特率>   串口波特率（仅直连 COM 口时生效，默认 115200）\n"
        << "  --alt <米>        目标起飞高度（单位：米，默认 5.0）\n"
        << "  --hover <秒>      到达目标高度后的悬停时间（单位：秒，默认 5.0）\n"
        << "  --skip-mode       跳过自动切入 OFFBOARD 模式步骤（当你已手动切好模式时使用）\n"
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
        } else if (match_value_option(i, argc, argv, "--hover", val)) {
            args.hover = std::stod(val);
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

    AcflyMavlinkController ctrl(args.connect, args.baud);
    int exit_code = 0;

    try {
        // 2. 连接飞控（通过 FlightSim TCP 转发或直接串口）
        ctrl.connect(15.0);
        std::cout << "==================================================" << std::endl;
        std::cout << format_str("任务开始：起飞至 %.1f 米 -> 悬停 %.1f 秒 -> 自动降落", args.alt, args.hover)
                  << std::endl;
        std::cout << "连接地址：" << args.connect << std::endl;
        std::cout << "提示：随时按 Ctrl+C 可触发紧急降落！" << std::endl;
        std::cout << "==================================================" << std::endl;

        // 3. 执行“起飞 -> 悬停 -> 降落”核心任务
        run_takeoff_and_land(ctrl, args.alt, args.hover, args.skip_mode);
        std::cout << "[完成] 起飞 5 米并降落任务全部执行完毕！" << std::endl;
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

    // 无论任务成功、报错还是被 Ctrl+C 中断，最终都会关闭后台线程和通信端口
    ctrl.close();
    return exit_code;
}
