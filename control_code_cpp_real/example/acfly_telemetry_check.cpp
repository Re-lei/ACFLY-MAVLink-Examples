// 拆桨遥测诊断程序入口（调用 acfly_missions.hpp 中的对应任务）
#include "acfly_missions.hpp"

int main(int argc, char* argv[]) {
    return run_telemetry_check_cli(argc, argv);
}
