// 室内实机自动起降程序入口（调用 acfly_missions.hpp 中的对应任务）
#include "acfly_missions.hpp"

int main(int argc, char* argv[]) {
    return run_takeoff_land_cli(argc, argv);
}
