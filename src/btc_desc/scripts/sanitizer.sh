#!/usr/bin/env bash
# btc_desc 内存检测开关：构建时打开/关闭 ASan(+UBSan)，运行节点时带上对应的 sanitizer 运行时选项
#
#   ./sanitizer.sh build [address,undefined]   用 sanitizer 构建本包（默认 address,undefined）
#   ./sanitizer.sh build thread                数据竞争检测（与 address 互斥，会覆盖上一次构建）
#   ./sanitizer.sh off                         恢复普通构建
#   ./sanitizer.sh run <node> [args...]        带 sanitizer 环境变量运行节点，如 btc_desc_get_node
#
# 运行时可用环境变量覆盖：
#   SAN_LOG_DIR   设了就按进程把报告写到该目录（asan.<pid>），否则直接打到终端
#   SAN_OPTS      追加到 ASAN_OPTIONS 的选项，如 "detect_leaks=0"
set -euo pipefail

PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS_DIR="$(cd "${PKG_DIR}/../.." && pwd)"
SUPP_FILE="${PKG_DIR}/scripts/sanitizer.supp"
BIN_DIR="${WS_DIR}/install/btc_desc/lib/btc_desc"

usage() {
    sed -n '2,11p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
    exit 1
}

setup_ros() {
    if [[ -z "${ROS_DISTRO:-}" && -f /opt/ros/foxy/setup.bash ]]; then
        # ROS 自带的 setup.bash 会引用未定义的变量，和 set -u 冲突，这里临时关掉
        set +u
        # shellcheck disable=SC1091
        source /opt/ros/foxy/setup.bash
        set -u
    fi
    # 运行节点前把工作空间的 install 也叠加进来（构建产物在 install/ 下）
    if [[ -f "${WS_DIR}/install/setup.bash" ]]; then
        set +u
        # shellcheck disable=SC1091
        source "${WS_DIR}/install/setup.bash"
        set -u
    fi
}

build() {
    # 用 ${1-...} 而不是 ${1:-...}：显式传空串表示关闭，不能退回默认值
    local sanitizer="${1-address,undefined}"
    shift || true
    setup_ros
    cd "${WS_DIR}"
    colcon build --packages-select btc_desc --cmake-args -DBTC_SANITIZER="${sanitizer}"
}

run() {
    local node="${1-}"
    shift || true
    setup_ros
    if [[ -z "${node}" || ! -x "${BIN_DIR}/${node}" ]]; then
        echo "找不到可执行文件 ${BIN_DIR}/${node}，先跑一次 ./sanitizer.sh build" >&2
        exit 1
    fi

    # 抑制文件只交给 LSAN_OPTIONS：GCC 9 的 libasan 解析 leak: 这类规则会失败，失败后它自己的
    # 信号处理还会反复报 DEADLYSIGNAL，把终端刷爆，所以 ASAN_OPTIONS 里不再带 suppressions
    local asan_opts="detect_leaks=1:halt_on_error=1:print_stacktrace=1"
    if [[ -n "${SAN_OPTS:-}" ]]; then
        asan_opts="${asan_opts}:${SAN_OPTS}"
    fi
    if [[ -n "${SAN_LOG_DIR:-}" ]]; then
        mkdir -p "${SAN_LOG_DIR}"
        asan_opts="${asan_opts}:log_path=${SAN_LOG_DIR}/asan"
    fi

    export ASAN_OPTIONS="${asan_opts}"
    export LSAN_OPTIONS="suppressions=${SUPP_FILE}:report_objects=1"
    export UBSAN_OPTIONS="print_stacktrace=1:halt_on_error=1"
    exec "${BIN_DIR}/${node}" "$@"
}

case "${1:-}" in
    build)
        shift
        build "$@"
        ;;
    off)
        shift
        build ""
        ;;
    run)
        shift
        run "$@"
        ;;
    *)
        usage
        ;;
esac
