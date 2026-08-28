#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$(cd "${SCRIPT_DIR}/../../.." && pwd)"

PACKAGE_NAME="robot_planner_controller"
TEST_NAME="test_a_star_planner"
SOURCE_PATTERN="*/src/robot_planner_controller/src/a_star_planner.cpp"

BUILD_BASE="${BUILD_BASE:-${WORKSPACE_DIR}/build_cov}"
INSTALL_BASE="${INSTALL_BASE:-${WORKSPACE_DIR}/install_cov}"
REPORT_DIR="${REPORT_DIR:-/tmp/a_star_planner_coverage}"
ALL_INFO="${ALL_INFO:-/tmp/a_star_all.info}"
FILTERED_INFO="${FILTERED_INFO:-/tmp/a_star_planner.info}"

need_cmd()
{
  if ! command -v "$1" >/dev/null 2>&1; then
    echo "缺少命令: $1" >&2
    exit 1
  fi
}

need_cmd colcon
need_cmd lcov
need_cmd genhtml

cd "${WORKSPACE_DIR}"

echo "[1/5] 使用覆盖率编译 ${PACKAGE_NAME}"
colcon build \
  --build-base "${BUILD_BASE}" \
  --install-base "${INSTALL_BASE}" \
  --packages-select "${PACKAGE_NAME}" \
  --cmake-force-configure \
  --cmake-args \
    -DCMAKE_BUILD_TYPE=Debug \
    "-DCMAKE_C_FLAGS=--coverage -O0 -g" \
    "-DCMAKE_CXX_FLAGS=--coverage -O0 -g" \
    "-DCMAKE_EXE_LINKER_FLAGS=--coverage"

echo "[2/5] 清零旧覆盖率计数"
lcov --zerocounters \
  --directory "${BUILD_BASE}/${PACKAGE_NAME}" \
  --rc lcov_branch_coverage=1

echo "[3/5] 运行 ${TEST_NAME}"
colcon test \
  --build-base "${BUILD_BASE}" \
  --install-base "${INSTALL_BASE}" \
  --packages-select "${PACKAGE_NAME}" \
  --ctest-args -R "${TEST_NAME}" --output-on-failure

echo "[4/5] 采集并提取 a_star_planner.cpp 覆盖率"
lcov --capture \
  --directory "${BUILD_BASE}/${PACKAGE_NAME}" \
  --output-file "${ALL_INFO}" \
  --rc lcov_branch_coverage=1

lcov --extract "${ALL_INFO}" \
  "${SOURCE_PATTERN}" \
  --output-file "${FILTERED_INFO}" \
  --rc lcov_branch_coverage=1

echo "[5/5] 生成覆盖率报告"
lcov --list "${FILTERED_INFO}" \
  --rc lcov_branch_coverage=1

genhtml "${FILTERED_INFO}" \
  --output-directory "${REPORT_DIR}" \
  --branch-coverage

echo
echo "覆盖率数据: ${FILTERED_INFO}"
echo "HTML 报告: ${REPORT_DIR}/index.html"
