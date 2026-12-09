#!/usr/bin/env bash
set -euo pipefail

# RK3566 Linux 原生一键编译脚本
# 用法:
#   ./build.sh                        # 默认 Release 全量/增量编译
#   ./build.sh acfly_telemetry_check  # 仅编译指定目标
#   BUILD_TYPE=Debug ./build.sh       # Debug 模式编译

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="${SCRIPT_DIR}/build"
BUILD_TYPE="${BUILD_TYPE:-Release}"
TARGET="${1:-}"

if ! command -v cmake >/dev/null 2>&1; then
    echo "[错误] 未找到 cmake，请先安装: sudo apt update && sudo apt install -y build-essential cmake" >&2
    exit 1
fi

GENERATOR_ARGS=()
if command -v ninja >/dev/null 2>&1; then
    GENERATOR_ARGS=(-G Ninja)
fi

NEED_CONFIGURE=0
if [ ! -f "${BUILD_DIR}/CMakeCache.txt" ]; then
    NEED_CONFIGURE=1
elif ! grep -q "CMAKE_HOME_DIRECTORY:INTERNAL=${SCRIPT_DIR}$" "${BUILD_DIR}/CMakeCache.txt" 2>/dev/null; then
    echo "[配置] 检测到 build 目录缓存路径不匹配（可能来自其它机器），自动清理重建..."
    rm -rf "${BUILD_DIR}"
    NEED_CONFIGURE=1
fi

if [ "${NEED_CONFIGURE}" -eq 1 ]; then
    echo "[配置] 正在配置 CMake (${BUILD_TYPE})..."
    cmake -S "${SCRIPT_DIR}" -B "${BUILD_DIR}" "${GENERATOR_ARGS[@]}" -DCMAKE_BUILD_TYPE="${BUILD_TYPE}"
fi

JOBS="$(nproc 2>/dev/null || echo 4)"
if [ -n "${TARGET}" ]; then
    echo "[编译] 正在编译目标: ${TARGET} (-j${JOBS})..."
    cmake --build "${BUILD_DIR}" --target "${TARGET}" --parallel "${JOBS}"
else
    echo "[编译] 正在编译全部实机控制程序 (-j${JOBS})..."
    cmake --build "${BUILD_DIR}" --parallel "${JOBS}"
fi

echo "[完成] 可执行文件位于: ${BUILD_DIR}/"
ls -lh "${BUILD_DIR}"/acfly_* 2>/dev/null || true
