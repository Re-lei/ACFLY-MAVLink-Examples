// 室内实机沿机头前飞 1m 程序入口（调用 acfly_missions.hpp 中的对应任务）
#include "acfly_missions.hpp"

int main(int argc, char* argv[]) {
    return run_forward_1m_cli(argc, argv);
}
