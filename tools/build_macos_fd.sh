#!/usr/bin/env bash
# ============================================================================
# LILYGO T-2CAN FD (H784-A / MCP2518FD) macOS 可复现隔离构建与二进制门禁脚本
# ----------------------------------------------------------------------------
# 用途：
# 1. 在系统受管临时目录 ($TMPDIR，绝不触碰 /tmp 或修改源码树) 将仓库暂存为标准包目录
#    T2CAN-Universal-v3.30.3-LP_YL，并在 PYTHONDONTWRITEBYTECODE=1 下运行契约与宿主回归测试；
# 2. 编译 3 个真实 ESP32-S3 固件目标：
#    - 目标 1: T-2CAN FD 实车候选固件 (zh-CN, T2CAN_CAN_A_FD=1, PSRAM=opi, app3M_fat9M_16MB)
#    - 目标 2: 经典版基线回归固件     (zh-CN, T2CAN_CAN_A_FD=0, app3M_fat9M_16MB)
#    - 目标 3: 独立离线台架验证固件   (tools/bench_verify_fd/bench_verify_fd.ino, PSRAM=opi)
# 3. 对产出二进制执行分区容量上限检查与 16 字节 FD 板型签名存在性/隔离性双向核验，输出 SHA-256。
# ============================================================================

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
ARDUINO_CLI="${ARDUINO_CLI:-arduino-cli}"
PYTHON_BIN="${PYTHON_BIN:-python3}"
OUTPUT_DIR="${1:-${REPO_ROOT}/../Final-Build-FD-v3.0}"

export PYTHONDONTWRITEBYTECODE=1

if [[ -z "${TMPDIR:-}" || "${TMPDIR}" == "/tmp"* ]]; then
  echo "[ERROR] TMPDIR 未指向 macOS 用户级临时目录，拒绝向 /tmp 写入临时文件。" >&2
  exit 1
fi

SKETCH_FILE="$(find "${REPO_ROOT}" -maxdepth 1 -name '*.ino' -print)"
if [[ "$(printf '%s\n' "${SKETCH_FILE}" | grep -c '.')" -ne 1 ]]; then
  echo "[ERROR] 仓库根目录必须存在且仅存在一个 .ino 主文件。" >&2
  exit 1
fi
FIRMWARE_BASE="$(basename "${SKETCH_FILE}" .ino)"

# H784-A 模组为 ESP32-S3-WROOM-1U (MCN16R8 = 16MB QIO Flash + 8MB OPI PSRAM)，显式传入 PSRAM=opi
FQBN_FD="esp32:esp32:esp32s3:FlashSize=16M,PartitionScheme=app3M_fat9M_16MB,PSRAM=opi,USBMode=hwcdc,CDCOnBoot=cdc,DFUOnBoot=default,MSCOnBoot=default,DebugLevel=none,EraseFlash=none,EventsCore=1,LoopCore=1,JTAGAdapter=default,UploadMode=default"
# 经典版回归保持与 Compile-T2CAN-Variants.ps1 完全一致的板卡参数
FQBN_CLASSIC="esp32:esp32:esp32s3:FlashSize=16M,PartitionScheme=app3M_fat9M_16MB,USBMode=hwcdc,CDCOnBoot=cdc,DFUOnBoot=default,MSCOnBoot=default,DebugLevel=none,EraseFlash=none,EventsCore=1,LoopCore=1,JTAGAdapter=default,UploadMode=default"

WORK_ROOT="$(mktemp -d "${TMPDIR%/}/t2can-fd-build-XXXXXX")"
cleanup() {
  "${PYTHON_BIN}" -B -c 'import shutil, sys; shutil.rmtree(sys.argv[1], ignore_errors=True)' "${WORK_ROOT}"
}
trap cleanup EXIT

mkdir -p "${OUTPUT_DIR}"
OUTPUT_ABS="$(cd "${OUTPUT_DIR}" && pwd)"

echo "=== [1/5] 暂存隔离源码并执行契约与宿主安全回归测试 ==="
STAGE_CHECK="${WORK_ROOT}/check/${FIRMWARE_BASE}"
"${PYTHON_BIN}" -B - "${REPO_ROOT}" "${STAGE_CHECK}" "${OUTPUT_ABS}" <<'PY'
import shutil
import subprocess
import sys
from pathlib import Path

repo = Path(sys.argv[1]).resolve()
stage = Path(sys.argv[2]).resolve()
out_dir = Path(sys.argv[3]).resolve()
skip_names = {".git", "build", "build_variants", "Final-Build", "__pycache__", ".pio"}

def ignore_fn(directory, names):
    cur = Path(directory)
    ignored = []
    for n in names:
        p = cur / n
        if n in skip_names or p.is_symlink() or p.resolve() == out_dir:
            ignored.append(n)
    return ignored

shutil.copytree(repo, stage, ignore=ignore_fn)
subprocess.run([sys.executable, "-B", str(stage / "tools/build_dashboard.py")], check=True)
PY

CXX_BIN="${CXX:-c++}"
"${CXX_BIN}" -std=c++17 -Wall -Wextra -Werror -Werror=parentheses \
  "${STAGE_CHECK}/tests/test_mcp2518fd_pure.cpp" -o "${WORK_ROOT}/pure_suite"
"${WORK_ROOT}/pure_suite"

PYTHONPATH="${STAGE_CHECK}/tests" "${PYTHON_BIN}" -B "${STAGE_CHECK}/tests/test_mcp2518fd_contract.py" -v
PYTHONPATH="${STAGE_CHECK}/tests" "${PYTHON_BIN}" -B "${STAGE_CHECK}/tests/test_tlssc_replay_host.py" -v
PYTHONPATH="${STAGE_CHECK}/tests" "${PYTHON_BIN}" -B "${STAGE_CHECK}/tests/test_diagnostics_contracts.py"
PYTHONPATH="${STAGE_CHECK}/tests" "${PYTHON_BIN}" -B "${STAGE_CHECK}/tests/test_web_serialization_contracts.py"
PYTHONPATH="${STAGE_CHECK}/tests" "${PYTHON_BIN}" -B "${STAGE_CHECK}/tests/test_maintenance_stop_host.py"
PYTHONPATH="${STAGE_CHECK}/tests" "${PYTHON_BIN}" -B "${STAGE_CHECK}/tests/test_profile_setup_backend_host.py"
PYTHONPATH="${STAGE_CHECK}/tests" "${PYTHON_BIN}" -B "${STAGE_CHECK}/tests/test_can_usb_mode_host.py"
PYTHONPATH="${STAGE_CHECK}/tests" "${PYTHON_BIN}" -B "${STAGE_CHECK}/tests/test_can_usb_task_host.py"
PYTHONPATH="${STAGE_CHECK}/tests" "${PYTHON_BIN}" -B "${STAGE_CHECK}/tests/test_can_usb_logger_contract.py"
PYTHONPATH="${STAGE_CHECK}/tests" "${PYTHON_BIN}" -B "${STAGE_CHECK}/tests/test_ota_receive_host.py"
PYTHONPATH="${STAGE_CHECK}/tests" "${PYTHON_BIN}" -B "${STAGE_CHECK}/tests/test_maintenance_ota_host.py"
PYTHONPATH="${STAGE_CHECK}/tests" "${PYTHON_BIN}" -B "${STAGE_CHECK}/tests/test_profile_nvs_host.py"
PYTHONPATH="${STAGE_CHECK}/tests" "${PYTHON_BIN}" -B "${STAGE_CHECK}/tests/test_v36c7_api_key_contract.py"

CXX_FD1_WRAPPER="${WORK_ROOT}/cxx_fd1.sh"
printf '#!/bin/sh\nexec %s -DT2CAN_CAN_A_FD=1 "$@"\n' "${CXX_BIN}" > "${CXX_FD1_WRAPPER}"
chmod +x "${CXX_FD1_WRAPPER}"
CXX="${CXX_FD1_WRAPPER}" PYTHONPATH="${STAGE_CHECK}/tests" "${PYTHON_BIN}" -B "${STAGE_CHECK}/tests/test_profile_setup_backend_host.py"
CXX="${CXX_FD1_WRAPPER}" PYTHONPATH="${STAGE_CHECK}/tests" "${PYTHON_BIN}" -B "${STAGE_CHECK}/tests/test_profile_nvs_host.py"

echo "=== [2/5] 编译目标 1: T-2CAN FD 实车候选固件 (zh-CN, T2CAN_CAN_A_FD=1, PSRAM=opi) ==="
STAGE_FD="${WORK_ROOT}/fd/work/${FIRMWARE_BASE}"
BUILD_FD="${WORK_ROOT}/fd/build"
ART_FD="${WORK_ROOT}/fd/artifacts"
mkdir -p "${BUILD_FD}" "${ART_FD}"
"${PYTHON_BIN}" -B -c '
import shutil, subprocess, sys
from pathlib import Path
src, dst = Path(sys.argv[1]), Path(sys.argv[2])
shutil.copytree(src, dst)
shutil.copyfile(src / "zh-CN/dashboard_source_zh-CN.html", dst / "dashboard_source.html")
subprocess.run([sys.executable, "-B", str(dst / "tools/build_dashboard.py")], check=True)
' "${STAGE_CHECK}" "${STAGE_FD}"
# 注意：必须在暂存目录的 build_opt.h 末尾追加编译宏，绝不传 compiler.cpp.extra_flags 覆盖 -fno-exceptions
printf '\n-DT2CAN_CAN_A_FD=1\n' >> "${STAGE_FD}/build_opt.h"

"${ARDUINO_CLI}" compile \
  --fqbn "${FQBN_FD}" \
  --build-path "${BUILD_FD}" \
  --output-dir "${ART_FD}" \
  "${STAGE_FD}" 2>&1 | tee "${OUTPUT_ABS}/compile-fd-zh-CN.log"

cp "${ART_FD}/${FIRMWARE_BASE}.ino.bin" "${OUTPUT_ABS}/${FIRMWARE_BASE}.zh-CN.FD.OTA.bin"
cp "${ART_FD}/${FIRMWARE_BASE}.ino.merged.bin" "${OUTPUT_ABS}/${FIRMWARE_BASE}.zh-CN.FD.FULLFLASH.merged.bin"

echo "=== [3/5] 编译目标 2: 经典版基线回归固件 (zh-CN, T2CAN_CAN_A_FD=0) ==="
STAGE_CL="${WORK_ROOT}/classic/work/${FIRMWARE_BASE}"
BUILD_CL="${WORK_ROOT}/classic/build"
ART_CL="${WORK_ROOT}/classic/artifacts"
mkdir -p "${BUILD_CL}" "${ART_CL}"
"${PYTHON_BIN}" -B -c '
import shutil, subprocess, sys
from pathlib import Path
src, dst = Path(sys.argv[1]), Path(sys.argv[2])
shutil.copytree(src, dst)
shutil.copyfile(src / "zh-CN/dashboard_source_zh-CN.html", dst / "dashboard_source.html")
subprocess.run([sys.executable, "-B", str(dst / "tools/build_dashboard.py")], check=True)
' "${STAGE_CHECK}" "${STAGE_CL}"

"${ARDUINO_CLI}" compile \
  --fqbn "${FQBN_CLASSIC}" \
  --build-path "${BUILD_CL}" \
  --output-dir "${ART_CL}" \
  "${STAGE_CL}" 2>&1 | tee "${OUTPUT_ABS}/compile-classic-zh-CN.log"

cp "${ART_CL}/${FIRMWARE_BASE}.ino.bin" "${OUTPUT_ABS}/${FIRMWARE_BASE}.zh-CN.OTA.bin"
cp "${ART_CL}/${FIRMWARE_BASE}.ino.merged.bin" "${OUTPUT_ABS}/${FIRMWARE_BASE}.zh-CN.FULLFLASH.merged.bin"

echo "=== [4/5] 编译目标 3: 独立离线台架验证固件 (bench_verify_fd.ino, PSRAM=opi, --warnings all) ==="
BUILD_BENCH="${WORK_ROOT}/bench/build"
ART_BENCH="${WORK_ROOT}/bench/artifacts"
mkdir -p "${BUILD_BENCH}" "${ART_BENCH}"

"${ARDUINO_CLI}" compile \
  --warnings all \
  --fqbn "${FQBN_FD}" \
  --build-path "${BUILD_BENCH}" \
  --output-dir "${ART_BENCH}" \
  "${STAGE_FD}/tools/bench_verify_fd" 2>&1 | tee "${OUTPUT_ABS}/compile-bench-verify-fd.log"

cp "${ART_BENCH}/bench_verify_fd.ino.bin" "${OUTPUT_ABS}/bench_verify_fd.OTA.bin"
cp "${ART_BENCH}/bench_verify_fd.ino.merged.bin" "${OUTPUT_ABS}/bench_verify_fd.FULLFLASH.merged.bin"

echo "=== [5/5] 执行二进制签名与分区容量双向校验并生成 SHA-256 摘要 ==="
"${PYTHON_BIN}" -B - "${OUTPUT_ABS}" "${FIRMWARE_BASE}" <<'PY'
import hashlib
import sys
from pathlib import Path

out_dir = Path(sys.argv[1])
base = sys.argv[2]
expected_sig = bytes.fromhex("543243414e46442d48373834412518fd")
max_app_bytes = 0x300000  # app3M_fat9M_16MB 单 OTA 槽上限 3,145,728 字节

fd_ota = out_dir / f"{base}.zh-CN.FD.OTA.bin"
fd_merged = out_dir / f"{base}.zh-CN.FD.FULLFLASH.merged.bin"
cl_ota = out_dir / f"{base}.zh-CN.OTA.bin"
cl_merged = out_dir / f"{base}.zh-CN.FULLFLASH.merged.bin"
bench_ota = out_dir / "bench_verify_fd.OTA.bin"
bench_merged = out_dir / "bench_verify_fd.FULLFLASH.merged.bin"

for p in (fd_ota, fd_merged, cl_ota, cl_merged, bench_ota, bench_merged):
    assert p.is_file() and p.stat().st_size > 0, f"Missing output binary: {p}"

for ota_bin in (fd_ota, cl_ota, bench_ota):
    sz = ota_bin.stat().st_size
    assert sz <= max_app_bytes, f"OTA binary exceeds 3MB partition: {ota_bin.name} ({sz} > {max_app_bytes})"

fd_ota_bytes = fd_ota.read_bytes()
fd_merged_bytes = fd_merged.read_bytes()
cl_ota_bytes = cl_ota.read_bytes()
bench_ota_bytes = bench_ota.read_bytes()

assert expected_sig in fd_ota_bytes, "FATAL: 16-byte FD board signature missing from FD OTA binary!"
assert expected_sig in fd_merged_bytes, "FATAL: 16-byte FD board signature missing from FD merged binary!"
assert expected_sig not in cl_ota_bytes, "FATAL: 16-byte FD board signature leaked into Classic OTA binary!"
assert expected_sig not in bench_ota_bytes, "FATAL: 16-byte FD board signature leaked into off-vehicle bench OTA binary!"

sig_offset = fd_ota_bytes.index(expected_sig)
print(f"[VERIFY PASS] FD 16-byte signature confirmed in {fd_ota.name} at offset 0x{sig_offset:X}")
print(f"[VERIFY PASS] Classic {cl_ota.name} & Bench {bench_ota.name} confirmed FREE of FD signature (OTA guard active)")

manifest_lines = []
for p in (fd_ota, fd_merged, cl_ota, cl_merged, bench_ota, bench_merged):
    digest = hashlib.sha256(p.read_bytes()).hexdigest()
    size = p.stat().st_size
    line = f"{digest}  {p.name}  ({size} bytes)"
    manifest_lines.append(line)
    print(line)

(out_dir / "SHA256SUMS.txt").write_text("\n".join(manifest_lines) + "\n", encoding="utf-8")
PY

echo "=== ALL 3 TARGETS BUILT AND VERIFIED SUCCESSFULLY ==="
echo "Output directory: ${OUTPUT_ABS}"
