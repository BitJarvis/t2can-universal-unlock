"""LILYGO T-2CAN FD (H784-A / MCP2518FD) 静态安全契约与宿主行为回归测试套件."""

import os
from pathlib import Path
import re
import subprocess
import tempfile
import unittest

from ota_host_fixture import JSON_WRITER

ROOT = Path(__file__).resolve().parents[1]
CXX = os.environ.get("CXX", "c++")


def extract_c_function(source_text: str, func_name: str) -> str:
    """按顶层 static 函数签名与配平大括号提取真实生产函数源码."""
    pattern = r"^static\s+[^;{}]*?\b" + re.escape(func_name) + r"\([^;{}]*?\)\s*\{"
    match = re.search(pattern, source_text, re.M)
    if not match:
        raise AssertionError(f"Function not found: {func_name}")
    pos = source_text.index("{", match.start()) + 1
    depth = 1
    while depth > 0:
        if source_text[pos] == "{":
            depth += 1
        elif source_text[pos] == "}":
            depth -= 1
        pos += 1
    return source_text[match.start() : pos] + "\n"


def compile_and_run_cpp(code: str, extra_args=None) -> None:
    """在系统自动清理的临时目录编译运行 C++17 测试程序，不在 tests/ 留任何产物."""
    with tempfile.TemporaryDirectory(prefix="t2can-fd-test-") as tmpdir:
        tmp = Path(tmpdir)
        (tmp / "nvs.h").write_text("#pragma once\n", encoding="utf-8")
        (tmp / "esp_timer.h").write_text("#pragma once\n#include <stdint.h>\ninline int64_t esp_timer_get_time(){return 1000;}\n", encoding="utf-8")
        flags = [
            CXX,
            "-std=c++17",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-Werror=parentheses",
            f"-I{tmp}",
            f"-I{ROOT}",
        ]
        if extra_args:
            flags.extend(extra_args)
        src = tmp / "test_host.cpp"
        exe = tmp / "test_host"
        src.write_text(code, encoding="utf-8")
        subprocess.run(flags + [str(src), "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True, timeout=15)


class Mcp2518fdSafetyContractTests(unittest.TestCase):
    """覆盖安全审查报告全部固件与台架契约项的自动化测试."""

    def test_pure_header_host_cpp_suite_with_werror_parentheses(self):
        pure_test = ROOT / "tests" / "test_mcp2518fd_pure.cpp"
        self.assertTrue(pure_test.is_file())
        with tempfile.TemporaryDirectory(prefix="t2can-fd-pure-") as tmpdir:
            exe = Path(tmpdir) / "pure_suite"
            subprocess.run(
                [
                    CXX,
                    "-std=c++17",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    "-Werror=parentheses",
                    str(pure_test),
                    "-o",
                    str(exe),
                ],
                check=True,
            )
            subprocess.run([str(exe)], check=True, timeout=10)

    def test_pin_config_untouched_and_no_selftest_or_forbidden_libs(self):
        pins = (ROOT / "pin_config.h").read_text(encoding="utf-8")
        for forbidden in ("MCP2515_INT", "T_2Can_Fd", "MCP2518_CS", "MCP2518_INT", "ESP_BOOT"):
            self.assertNotIn(forbidden, pins)

        ino = next(ROOT.glob("*.ino")).read_text(encoding="utf-8")
        self.assertIn("#define T2CAN_SERIAL_DIAGNOSTICS 0", ino)

        all_fw = "\n".join(
            p.read_text(encoding="utf-8")
            for p in list(ROOT.glob("*.h")) + list(ROOT.glob("*.ino"))
        )
        # 实车固件严禁暴露 /api/fd_selftest 或第三方缺陷驱动
        self.assertNotIn("/api/fd_selftest", all_fw)
        self.assertNotIn("ACAN2517FD", all_fw)
        self.assertNotIn("Longan_CANFD", all_fw)

        fd_drv = (ROOT / "mcp2518fd_can_a.h").read_text(encoding="utf-8")
        self.assertNotIn("MCP2515_RST", fd_drv)
        self.assertNotIn("GPIO_NUM_9", fd_drv)
        self.assertNotIn("GPIO_NUM_3", fd_drv)
        self.assertIn("MCP2518FD_SPI_CLOCK_HZ = 8000000UL", fd_drv)
        self.assertIn("/api/fd_diag", (ROOT / "web_api.h").read_text(encoding="utf-8"))
        self.assertIn("/api/fd_bus_mode", (ROOT / "web_api.h").read_text(encoding="utf-8"))

        bench = (ROOT / "tools" / "bench_verify_fd" / "bench_verify_fd.ino").read_text(encoding="utf-8")
        self.assertIn("OFF-VEHICLE BENCH USE ONLY", bench)
        self.assertIn("MCP2518FD_MODE_INT_LOOPBACK", bench)
        self.assertNotIn("setBenchOpmod(MCP2518FD_MODE_EXT_LOOPBACK_FORBIDDEN", bench)
        self.assertIn("(t0Us - r0BeforeUs) > 500ULL", bench)
        self.assertIn("(t1Us - r1BeforeUs) <= 500ULL", bench)

    def test_fd_preprocessor_branches_keep_balanced_braces(self):
        target_files = [
            ROOT / "can_core.h",
            ROOT / "can_runtime.h",
            ROOT / "can_usb_logger.h",
            ROOT / "can_usb_logger_task.h",
            ROOT / "vehicle_profile.h",
            ROOT / "web_api.h",
            next(ROOT.glob("*.ino")),
        ]
        for path in target_files:
            lines = path.read_text(encoding="utf-8").splitlines()
            stack = []
            for lineno, line in enumerate(lines, 1):
                stripped = line.strip()
                if stripped.startswith("#if T2CAN_CAN_A_FD"):
                    stack.append([lineno, 0])
                elif stripped.startswith("#if") and stack:
                    stack.append([lineno, None])
                elif stripped.startswith("#else") and stack:
                    if stack[-1][1] is not None:
                        self.assertEqual(
                            stack[-1][1],
                            0,
                            f"Unbalanced braces before #else in {path.name}:{lineno}",
                        )
                        stack[-1][1] = 0
                elif stripped.startswith("#endif") and stack:
                    top = stack.pop()
                    if top[1] is not None:
                        self.assertEqual(
                            top[1],
                            0,
                            f"Unbalanced braces before #endif in {path.name}:{lineno}",
                        )
                elif stack:
                    # 统计非注释行中的大括号增量
                    code_only = re.sub(r"//.*", "", line)
                    code_only = re.sub(r'"(?:\\.|[^"\\])*"', '""', code_only)
                    delta = code_only.count("{") - code_only.count("}")
                    for frame in reversed(stack):
                        if frame[1] is not None:
                            frame[1] += delta
                            break

    def test_default_passive_listen_only_and_profile_save_host(self):
        harness = r'''
#include <cassert>
#include <cstdint>
#include <cstring>
#include <map>
#include <set>
#include <string>
#include <vector>

std::map<std::string, std::map<std::string, unsigned>> disk;
bool failUsbOpen = false;
bool failUsbPut = false;

struct Preferences {
  std::string ns;
  bool begin(const char *n, bool ro) {
    ns = n;
    if (ns == "usblog" && failUsbOpen) return false;
    if (ro && !disk.count(ns)) return false;
    if (!ro) disk[ns];
    return true;
  }
  bool isKey(const char *k) { return disk[ns].count(k) > 0; }
  unsigned get(const char *k, unsigned d) {
    auto &m = disk[ns];
    return m.count(k) ? m[k] : d;
  }
  bool getBool(const char *k, bool d) { return get(k, d ? 1u : 0u) != 0u; }
  uint8_t getUChar(const char *k, uint8_t d) { return (uint8_t)get(k, d); }
  size_t putBool(const char *k, bool v) {
    if (ns == "usblog" && failUsbPut) return 0;
    disk[ns][k] = v ? 1u : 0u;
    return 1;
  }
  size_t putUChar(const char *k, uint8_t v) {
    disk[ns][k] = v;
    return 1;
  }
  void end() {}
};

using esp_err_t = int;
using nvs_handle_t = unsigned;
using nvs_type_t = unsigned;
constexpr int ESP_OK = 0, ESP_ERR_NVS_NOT_FOUND = 1, ESP_ERR_NVS_TYPE_MISMATCH = 2, ESP_ERR_NVS_INVALID_LENGTH = 3, ESP_FAIL = -1;
constexpr nvs_type_t NVS_TYPE_U8 = 1, NVS_TYPE_U16 = 2, NVS_TYPE_U32 = 4, NVS_TYPE_BLOB = 66;
enum nvs_open_mode_t { NVS_READONLY, NVS_READWRITE };
std::map<unsigned, std::string> handles;
unsigned nextHandle = 0;

esp_err_t nvs_open(const char *ns, nvs_open_mode_t mode, nvs_handle_t *out) {
  if (std::string(ns) == "usblog" && failUsbOpen) return ESP_FAIL;
  if (!disk.count(ns) && mode == NVS_READONLY) return ESP_ERR_NVS_NOT_FOUND;
  if (mode == NVS_READWRITE) disk[ns];
  *out = ++nextHandle;
  handles[*out] = ns;
  return ESP_OK;
}
void nvs_close(nvs_handle_t h) { handles.erase(h); }
int rawGet(nvs_handle_t h, const char *k, unsigned &v) {
  auto ns = handles[h];
  if (!disk[ns].count(k)) return ESP_ERR_NVS_NOT_FOUND;
  v = disk[ns][k];
  return ESP_OK;
}
int nvs_get_u8(nvs_handle_t h, const char *k, uint8_t *out) { unsigned v=0; int r=rawGet(h,k,v); if(r==ESP_OK)*out=v; return r; }
int nvs_get_u16(nvs_handle_t h, const char *k, uint16_t *out) { unsigned v=0; int r=rawGet(h,k,v); if(r==ESP_OK)*out=v; return r; }
int nvs_get_u32(nvs_handle_t h, const char *k, uint32_t *out) { unsigned v=0; int r=rawGet(h,k,v); if(r==ESP_OK)*out=v; return r; }
int nvs_find_key(nvs_handle_t h, const char *k, nvs_type_t *t) {
  auto ns = handles[h];
  if (disk[ns].count(k)) { *t = NVS_TYPE_U8; return ESP_OK; }
  return ESP_ERR_NVS_NOT_FOUND;
}
int nvs_get_blob(nvs_handle_t, const char *, void *, size_t *) { return ESP_ERR_NVS_NOT_FOUND; }
int nvs_set_blob(nvs_handle_t, const char *, const void *, size_t) { return ESP_OK; }
int nvs_commit(nvs_handle_t) { return ESP_OK; }

using portMUX_TYPE = int;
constexpr int portMUX_INITIALIZER_UNLOCKED = 0;
void portENTER_CRITICAL(portMUX_TYPE *) {}
void portEXIT_CRITICAL(portMUX_TYPE *) {}
using TaskHandle_t = void *;
void xTaskCreatePinnedToCore(void (*)(void *), const char *, int, void *, int, TaskHandle_t *, int) {}

#define ARDUINO 1
#include "vehicle_profile.h"
#include "can_usb_logger.h"
static void canUsbTask(void *) {}
'''

        fd_main = (
            harness
            + r'''
int main() {
  // 1) 空 NVS 下 FD 板必须默认 passive=true (Listen-Only)
  disk.clear();
  canUsbLoadMode();
  assert(canUsbPassive());

  // 2) usblog 命名空间存在但无 passive 键时仍必须为 true
  disk["usblog"]["other"] = 1;
  canUsbLoadMode();
  assert(canUsbPassive());

  // 3) 首次保存车型必须自动写入 usblog.passive=1
  disk.clear();
  assert(vehicleProfileSave(VEHICLE_MODEL_Y_LEGACY, VEHICLE_TOPOLOGY_STANDARD_PARTY_CHASSIS, TURN_SIGNAL_UNSET));
  assert(disk["usblog"].count("passive") == 1 && disk["usblog"]["passive"] == 1u);

  // 4) 若 usblog 写入失败，保存车型必须失败拒绝
  disk.clear();
  failUsbPut = true;
  assert(!vehicleProfileSave(VEHICLE_MODEL_Y_LEGACY, VEHICLE_TOPOLOGY_STANDARD_PARTY_CHASSIS, TURN_SIGNAL_UNSET));
  assert(disk.count("v3profile") == 0);
  failUsbPut = false;

  // 5) 用户显式授权 passive=false 后，canUsbLoadMode 与车型切换保留显式值
  assert(canUsbSaveMode(false));
  canUsbLoadMode();
  assert(!canUsbPassive());
  assert(vehicleProfileSave(VEHICLE_MODEL_Y_JUNIPER, VEHICLE_TOPOLOGY_STANDARD_PARTY_CHASSIS, TURN_SIGNAL_UNSET));
  assert(disk["usblog"]["passive"] == 0u);
  return 0;
}
'''
        )
        compile_and_run_cpp(
            fd_main,
            ["-DT2CAN_CAN_A_FD=1", "-Wno-unused-function", "-Wno-unused-const-variable"],
        )

        classic_main = (
            harness
            + r'''
int main() {
  disk.clear();
  canUsbLoadMode();
  assert(!canUsbPassive());
  return 0;
}
'''
        )
        compile_and_run_cpp(
            classic_main,
            ["-DT2CAN_CAN_A_FD=0", "-Wno-unused-function", "-Wno-unused-const-variable"],
        )

    def test_ota_sliding_window_board_signature_host(self):
        src = (ROOT / "web_api.h").read_text(encoding="utf-8")
        ota_slice = src[src.index("// ─── OTA update") : src.index("static uint8_t researchCaptureParseSlot")]
        code = (
            r'''
#include <cassert>
#include <cstring>
#include <cstdint>
#include <string>
#include <vector>
using String = std::string;
enum { UPLOAD_FILE_START, UPLOAD_FILE_WRITE, UPLOAD_FILE_END, UPLOAD_FILE_ABORTED };
struct HTTPUpload {
  int status = 0;
  String filename = "fw.bin";
  unsigned char *buf = nullptr;
  unsigned currentSize = 0, totalSize = 0;
} upload;
struct Client { unsigned timeout = 5000; void setTimeout(unsigned n) { timeout = n; } } client;
String response;
int responseCode = 0;
struct Server {
  HTTPUpload &upload() { return ::upload; }
  Client &client() { return ::client; }
  void sendHeader(const char *, const char *) {}
  void send(int code, const char *, const String &body) { responseCode = code; response = body; }
} server;
'''
            + JSON_WRITER
            + r'''
#define T2CAN_SERIAL_PRINTF(...) ((void)0)
#define T2CAN_SERIAL_PRINTLN(...) ((void)0)
#define UPDATE_SIZE_UNKNOWN 0
bool otaInProgress = false, otaSuccess = false, otaError = false;
uint32_t otaBytes = 0, otaTotal = 0, otaAttempt = 0;
char otaErrMsg[96] = {};
const char *otaStage = "idle";
uint8_t otaUpdateError = 0;
bool otaUploadEnded = false;
int endCalls = 0, abortCalls = 0, reboots = 0;

bool prepareCanForMaintenance() { return true; }
void delay(int) {}
struct Updater {
  uint8_t err = 0;
  bool begin(int) { err = 0; return true; }
  const char *errorString() { return "Err"; }
  uint8_t getError() { return err; }
  unsigned write(unsigned char *, unsigned n) { return n; }
  bool end(bool = false) { ++endCalls; return true; }
  void abort() { ++abortCalls; err = 12; }
} Update;
void restartT2CanSafely() { ++reboots; }
'''
            + ota_slice
            + r'''
void sendChunk(std::vector<uint8_t> &chunk, uint32_t &runningTotal) {
  upload.status = UPLOAD_FILE_WRITE;
  upload.buf = chunk.data();
  upload.currentSize = (unsigned)chunk.size();
  upload.totalSize = runningTotal;
  httpOtaUpload();
  runningTotal += (uint32_t)chunk.size();
}

int main() {
  // 1) 无 FD 签名的经典版固件必须在 Update.end(true) 前被拦截并返回 400
  endCalls = abortCalls = reboots = 0;
  upload.status = UPLOAD_FILE_START;
  httpOtaUpload();
  uint32_t total = 0;
  std::vector<uint8_t> classicA(512, 0xAA);
  std::vector<uint8_t> classicB(512, 0x55);
  sendChunk(classicA, total);
  sendChunk(classicB, total);
  upload.status = UPLOAD_FILE_END;
  upload.currentSize = 0;
  upload.totalSize = total;
  httpOtaUpload();
  httpOtaFinish();
  assert(otaError && !otaSuccess);
  assert(std::string(otaStage) == "board_signature");
  assert(endCalls == 0 && abortCalls == 1 && reboots == 0);
  assert(responseCode == 400);
  httpOtaStatus();
  assert(responseCode == 200);

  // 2) 含 16B FD 签名且跨两个分片 (15 + 1) 切分时必须通过并正常提交重启
  uint8_t sig[16] = {};
  for (size_t i = 0; i < 16; ++i) sig[i] = mcp2518fdOtaSignatureBytePure(i);
  endCalls = abortCalls = reboots = 0;
  upload.status = UPLOAD_FILE_START;
  httpOtaUpload();
  total = 0;
  std::vector<uint8_t> part1(200, 0x11);
  part1.insert(part1.end(), sig, sig + 15);
  std::vector<uint8_t> part2;
  part2.push_back(sig[15]);
  part2.resize(300, 0x22);
  sendChunk(part1, total);
  sendChunk(part2, total);
  upload.status = UPLOAD_FILE_END;
  upload.currentSize = 0;
  upload.totalSize = total;
  httpOtaUpload();
  httpOtaFinish();
  assert(otaSuccess && !otaError);
  assert(endCalls == 1 && abortCalls == 0 && reboots == 1);
  assert(responseCode == 200);
  return 0;
}
'''
        )
        compile_and_run_cpp(code, ["-DT2CAN_CAN_A_FD=1"])

    def test_maintenance_quiesce_and_unquiesced_task_never_deleted_host(self):
        core_text = (ROOT / "can_core.h").read_text(encoding="utf-8")
        rt_text = (ROOT / "can_runtime.h").read_text(encoding="utf-8")
        extracted = (
            extract_c_function(core_text, "canMaintenanceActive")
            + extract_c_function(core_text, "setCanTxAdministrativeHold")
            + extract_c_function(rt_text, "prepareCanForMaintenance")
            + extract_c_function(rt_text, "recoveryStopCanTasksChecked")
            + extract_c_function(rt_text, "recoveryStartCanTasks")
        )
        code = (
            r'''
#include <cassert>
#include <cstddef>
#include <cstdint>
using esp_err_t = int;
using TaskHandle_t = void *;
using BaseType_t = int;
constexpr int ESP_OK = 0, ESP_ERR_INVALID_ARG = 0x102, ESP_ERR_INVALID_STATE = 0x103;
constexpr int pdTRUE = 1, pdPASS = 1, pdFAIL = 0, portMAX_DELAY = 10000;
constexpr int TWAI_STATE_RUNNING = 0, TWAI_STATE_STOPPED = 1, TWAI_STATE_RECOVERING = 3;
constexpr int MCP2515_RST = 9, CAN_TX = 7, CAN_RX = 6, INPUT = 0;
constexpr uint32_t RECOVERY_TASK_STOP_SETTLE_MS = 50;
#define pdMS_TO_TICKS(x) (x)
#define T2CAN_SERIAL_PRINTLN(...) ((void)0)

enum Mcp2518fdBootParkReason : uint8_t {
  MCP2518FD_PARK_NONE = 0u,
  MCP2518FD_PARK_RECOVERY_UNQUIESCED = 4u,
};

bool canMaintenanceRequested = false, canMaintenanceSupervisorParked = false;
bool canMaintenancePreparing = false, canMaintenanceStopped = false;
bool canMaintenanceObservedCanRuntime = false;
bool canTwaiNeverInstalledOnBoot = false;
bool canTwaiUninstalledConfirmed = false;
bool recoveryTasksLastQuiesced = true;
volatile bool canTxAdministrativeHold = false;
bool canTxAdministrativeRequested = false;
bool vehicleProfileSetupMode = false, vehicleProfileNvsError = false;
bool canTasksStopping = false, canTaskMcpQuiesced = false, canTaskTwaiQuiesced = false;
bool mcpReady = true, twaiReady = true, mcpSpiStarted = true;
TaskHandle_t canSupervisorHandle = (TaskHandle_t)1;
TaskHandle_t canTaskMcpHandle = (TaskHandle_t)2;
TaskHandle_t canTaskTwaiHandle = (TaskHandle_t)3;
int canTxBarrierMutex = 1;
TaskHandle_t currentTask = (TaskHandle_t)9;
uint32_t canTaskMcpHeartbeatMs = 10, canTaskTwaiHeartbeatMs = 10;
int canTaskMcpDiagnostics = 0, canTaskTwaiDiagnostics = 0;
void canTaskDiagnosticsResetPure(int &) {}

bool quiesceOk = true;
int quiesceCalls = 0;
int parkReasonRecorded = 0;
struct MockFdCanA {
  bool quiesce(bool) { ++quiesceCalls; return quiesceOk; }
  bool isSpiStarted() const { return false; }
  void recordInPlaceSafePark(Mcp2518fdBootParkReason r, bool) { parkReasonRecorded = (int)r; }
} Can_A;

uint32_t now = 0;
bool tasksWillQuiesce = true;
int deletedTasks = 0;
int statusResult = ESP_OK, twaiState = TWAI_STATE_RUNNING;
bool failTaskBCreate = false;

bool canUsbTxHeld() { return false; }
uint32_t millis() { return now; }
TaskHandle_t xTaskGetCurrentTaskHandle() { return currentTask; }
int xSemaphoreTake(int, int) { return pdTRUE; }
void xSemaphoreGive(int) {}
void vTaskDelay(int ticks) {
  now += (uint32_t)ticks;
  canMaintenanceSupervisorParked = true;
  if (tasksWillQuiesce) {
    canTaskMcpQuiesced = true;
    canTaskTwaiQuiesced = true;
  }
}
void vTaskDelete(TaskHandle_t) { ++deletedTasks; }
void pinMode(int pin, int) { assert(pin != MCP2515_RST); }
void digitalWrite(int pin, int) { assert(pin != MCP2515_RST); }
struct twai_status_info_t { int state; };
int twai_get_status_info(twai_status_info_t *s) { s->state = twaiState; return statusResult; }
int twai_stop() { twaiState = TWAI_STATE_STOPPED; return ESP_OK; }
int twai_driver_uninstall() { statusResult = ESP_ERR_INVALID_ARG; return ESP_OK; }
void invalidateCanTxStateForFullRecovery() {}
void canTaskMcp(void *) {}
void canTaskTwai(void *) {}
BaseType_t xTaskCreatePinnedToCore(void (*fn)(void *), const char *, int, void *, int, TaskHandle_t *out, int) {
  if (fn == canTaskTwai && failTaskBCreate) return pdFAIL;
  *out = (fn == canTaskMcp) ? (TaskHandle_t)2 : (TaskHandle_t)3;
  return pdPASS;
}

void resetAll() {
  canMaintenanceRequested = canMaintenanceSupervisorParked = canMaintenancePreparing = canMaintenanceStopped = false;
  canMaintenanceObservedCanRuntime = canTwaiNeverInstalledOnBoot = canTwaiUninstalledConfirmed = false;
  recoveryTasksLastQuiesced = true;
  canTxAdministrativeHold = canTxAdministrativeRequested = false;
  vehicleProfileSetupMode = vehicleProfileNvsError = false;
  canTasksStopping = canTaskMcpQuiesced = canTaskTwaiQuiesced = false;
  mcpReady = twaiReady = mcpSpiStarted = true;
  canSupervisorHandle = (TaskHandle_t)1;
  canTaskMcpHandle = (TaskHandle_t)2;
  canTaskTwaiHandle = (TaskHandle_t)3;
  quiesceOk = true; quiesceCalls = 0; parkReasonRecorded = 0;
  now = 0; tasksWillQuiesce = true; deletedTasks = 0;
  statusResult = ESP_OK; twaiState = TWAI_STATE_RUNNING; failTaskBCreate = false;
}
'''
            + extracted
            + r'''
int main() {
  // 1) Can_A.quiesce(true) 超时失败时，prepareCanForMaintenance 必须返回 false (stop_unconfirmed)
  resetAll();
  quiesceOk = false;
  assert(!prepareCanForMaintenance());
  assert(quiesceCalls == 1 && !canMaintenanceStopped && canTxAdministrativeHold);

  // 2) Can_A.quiesce(true) 确认成功后，零 GPIO9 操作完成安全停机
  resetAll();
  assert(prepareCanForMaintenance());
  assert(quiesceCalls == 1 && canMaintenanceStopped && canTwaiUninstalledConfirmed);

  // 3) 非 Setup 态且未记录合法卸载/未记录从未安装时，ESP_ERR_INVALID_ARG 必须被拒绝
  resetAll();
  canMaintenanceObservedCanRuntime = true;
  canSupervisorHandle = canTaskMcpHandle = canTaskTwaiHandle = nullptr;
  mcpReady = twaiReady = false;
  statusResult = ESP_ERR_INVALID_ARG;
  canTwaiNeverInstalledOnBoot = false;
  canTwaiUninstalledConfirmed = false;
  assert(!prepareCanForMaintenance());

  // 4) 部分初始化已确认静默 (partial_init_quiesced)：canMaintenanceObservedCanRuntime==true (绝不借用 setupOnly)，
  //    但 canTwaiNeverInstalledOnBoot==true 且 Can_A.quiesce(true)==true，必须允许离车救砖维护停机！
  resetAll();
  canMaintenanceObservedCanRuntime = true;
  vehicleProfileSetupMode = true;
  canSupervisorHandle = canTaskMcpHandle = canTaskTwaiHandle = nullptr;
  mcpReady = twaiReady = false;
  statusResult = ESP_ERR_INVALID_ARG;
  canTwaiNeverInstalledOnBoot = true;
  canTwaiUninstalledConfirmed = false;
  assert(prepareCanForMaintenance());
  assert(canMaintenanceObservedCanRuntime && canMaintenanceStopped);

  // 4b) 若进入 prepareCanForMaintenance 前 twaiReady==true，即使残留 canTwaiNeverInstalledOnBoot/Uninstalled，
  //     也绝不能在清空 twaiReady 后误放行 ESP_ERR_INVALID_ARG！
  resetAll();
  canMaintenanceObservedCanRuntime = true;
  vehicleProfileSetupMode = true;
  canSupervisorHandle = canTaskMcpHandle = canTaskTwaiHandle = nullptr;
  mcpReady = false;
  twaiReady = true;
  statusResult = ESP_ERR_INVALID_ARG;
  canTwaiNeverInstalledOnBoot = true;
  canTwaiUninstalledConfirmed = true;
  assert(!prepareCanForMaintenance());

  // 4c) 已由硬恢复显式停机并卸载确认 (canTwaiUninstalledConfirmed==true) 时允许完成维护停机
  resetAll();
  canMaintenanceObservedCanRuntime = true;
  canSupervisorHandle = canTaskMcpHandle = canTaskTwaiHandle = nullptr;
  mcpReady = twaiReady = false;
  statusResult = ESP_ERR_INVALID_ARG;
  canTwaiNeverInstalledOnBoot = false;
  canTwaiUninstalledConfirmed = true;
  assert(prepareCanForMaintenance());

  // 5) recoveryStopCanTasksChecked 在任务未静默时等待满 1000ms，严禁调用 vTaskDelete！
  resetAll();
  tasksWillQuiesce = false;
  assert(!recoveryStopCanTasksChecked());
  assert(now >= 1000u && deletedTasks == 0 && !recoveryTasksLastQuiesced);
  assert(canTxAdministrativeHold && parkReasonRecorded == MCP2518FD_PARK_RECOVERY_UNQUIESCED);

  // 6) recoveryStartCanTasks 在 CAN B 任务创建失败且 CAN A 未静默时同样严禁调用 vTaskDelete！
  resetAll();
  canTaskMcpHandle = canTaskTwaiHandle = nullptr;
  failTaskBCreate = true;
  tasksWillQuiesce = false;
  assert(!recoveryStartCanTasks());
  assert(now >= 1000u && deletedTasks == 0 && canTxAdministrativeHold);
  return 0;
}
'''
        )
        compile_and_run_cpp(code, ["-DT2CAN_CAN_A_FD=1"])

    def test_setup_in_place_safe_park_never_loops_restart_host(self):
        ino_text = next(ROOT.glob("*.ino")).read_text(encoding="utf-8")
        fd_boot_block = ino_text.split("#if T2CAN_CAN_A_FD\n  // ══ LILYGO T-2CAN FD", 1)[1].split(
            "\n#else\n  // ══ Init CAN A (MCP2515)", 1
        )[0]
        fd_boot_no_comments = re.sub(r"//.*", "", fd_boot_block)
        self.assertNotIn("restartT2CanSafely(", fd_boot_no_comments)
        code = (
            r'''
#include <cassert>
#include <cstddef>
#include <cstdint>
using esp_err_t = int;
using gpio_num_t = int;
using TaskHandle_t = void *;
using BaseType_t = int;
constexpr int ESP_OK = 0, ESP_FAIL = -1, pdPASS = 1, pdFAIL = 0;
constexpr int CAN_TX = 7, CAN_RX = 6, INPUT = 0;
constexpr int TWAI_MODE_LISTEN_ONLY = 2, TWAI_MODE_NORMAL = 0, TWAI_STATE_RUNNING = 0;
constexpr uint32_t TWAI_TX_QUEUE_LEN = 16;
constexpr uint32_t TWAI_ALERT_TX_FAILED = 1, TWAI_ALERT_ERR_PASS = 2, TWAI_ALERT_BUS_ERROR = 4;
constexpr uint32_t TWAI_ALERT_BUS_OFF = 8, TWAI_ALERT_RX_DATA = 16, TWAI_ALERT_RX_QUEUE_FULL = 32;
#define TWAI_GENERAL_CONFIG_DEFAULT(tx, rx, mode) {mode, 0, 0}
#define TWAI_TIMING_CONFIG_500KBITS() {500}
#define TWAI_FILTER_CONFIG_ACCEPT_ALL() {0}
#define T2CAN_SERIAL_PRINTLN(...) ((void)0)
#define T2CAN_SERIAL_PRINTF(...) ((void)0)

enum Mcp2518fdBootParkReason : uint8_t {
  MCP2518FD_PARK_NONE = 0u,
  MCP2518FD_PARK_CAN_A_INIT_FAILED = 1u,
  MCP2518FD_PARK_CAN_B_INIT_FAILED = 2u,
  MCP2518FD_PARK_TASK_CREATE_FAILED = 3u,
};
struct twai_general_config_t { int mode; int rx_queue_len; int tx_queue_len; };
struct twai_timing_config_t { int kbps; };
struct twai_filter_config_t { int f; };
struct twai_status_info_t { int state; };

bool mcpReady = false, twaiReady = false, mcpSpiStarted = false;
bool canMaintenanceObservedCanRuntime = false;
bool canTwaiNeverInstalledOnBoot = false, canTwaiUninstalledConfirmed = false;
bool canTxAdministrativeHold = false, vehicleProfileSetupMode = false;
uint32_t canInitTime = 0, bootCapCanInitDoneMs = 0xFFFFFFFFu, bootCapCanTasksStartedMs = 0xFFFFFFFFu;
TaskHandle_t webTaskHandle = nullptr, canTaskMcpHandle = nullptr, canTaskTwaiHandle = nullptr, canSupervisorHandle = nullptr;

bool mockMcpInitOk = false, mockQuiesceOk = true;
esp_err_t mockTwaiInstall = ESP_OK, mockTwaiStart = ESP_OK, mockTwaiUninstall = ESP_OK;
int webTaskStarts = 0, lastParkReason = 0;
bool lastParkAllQuiesced = false;

struct MockCanA {
  bool quiesce(bool) { return mockQuiesceOk; }
  bool isSpiStarted() const { return false; }
  void recordInPlaceSafePark(Mcp2518fdBootParkReason r, bool q) {
    lastParkReason = (int)r;
    lastParkAllQuiesced = q;
  }
} Can_A;

bool mcpInitChecked() { mcpReady = mockMcpInitOk; return mockMcpInitOk; }
bool canUsbPassive() { return true; }
void setCanTxAdministrativeHold(bool h) { canTxAdministrativeHold = h; }
const char *esp_err_to_name(esp_err_t) { return "ERR"; }
esp_err_t twai_driver_install(const twai_general_config_t *, const twai_timing_config_t *, const twai_filter_config_t *) { return mockTwaiInstall; }
esp_err_t twai_start() { return mockTwaiStart; }
esp_err_t twai_get_status_info(twai_status_info_t *s) { s->state = TWAI_STATE_RUNNING; return ESP_OK; }
esp_err_t twai_stop() { return ESP_OK; }
esp_err_t twai_driver_uninstall() { return mockTwaiUninstall; }
esp_err_t twai_reconfigure_alerts(uint32_t, uint32_t *) { return ESP_OK; }
void pinMode(int, int) {}
void canTwaiResetErrorAlertWindow() {}
uint32_t millis() { return 123; }
void bootCaptureMarkOnce(uint32_t *p) { *p = 123; }
bool recoveryStopCanTasksChecked() { return true; }
void webTask(void *) {}
void canTaskMcp(void *) {}
void canTaskTwai(void *) {}
void canSupervisorTask(void *) {}
BaseType_t xTaskCreatePinnedToCore(void (*fn)(void *), const char *, int, void *, int, TaskHandle_t *out, int) {
  if (fn == webTask) ++webTaskStarts;
  *out = (TaskHandle_t)1;
  return pdPASS;
}

void runBootBlock() {
  // ══ LILYGO T-2CAN FD'''
            + fd_boot_block
            + r'''
}

void resetBoot() {
  mcpReady = twaiReady = mcpSpiStarted = false;
  canMaintenanceObservedCanRuntime = canTwaiNeverInstalledOnBoot = canTwaiUninstalledConfirmed = false;
  canTxAdministrativeHold = vehicleProfileSetupMode = false;
  webTaskStarts = lastParkReason = 0;
  lastParkAllQuiesced = false;
  mockMcpInitOk = true; mockQuiesceOk = true;
  mockTwaiInstall = ESP_OK; mockTwaiStart = ESP_OK; mockTwaiUninstall = ESP_OK;
}

int main() {
  // 情形 A (partial_init_quiesced): CAN A 失败但已确认停入 Config(0x04) ->
  //   canMaintenanceObservedCanRuntime 必须为 true (严禁借用 setupOnly)，且 canTwaiNeverInstalledOnBoot==true
  resetBoot();
  mockMcpInitOk = false;
  mockQuiesceOk = true;
  runBootBlock();
  assert(vehicleProfileSetupMode && canTxAdministrativeHold && webTaskStarts == 1);
  assert(lastParkReason == MCP2518FD_PARK_CAN_A_INIT_FAILED && lastParkAllQuiesced);
  assert(canMaintenanceObservedCanRuntime && canTwaiNeverInstalledOnBoot && !canTwaiUninstalledConfirmed);

  // 情形 B (stop_unconfirmed): CAN A 初始化失败且停机未确认 (SPI 断线)
  resetBoot();
  mockMcpInitOk = false;
  mockQuiesceOk = false;
  runBootBlock();
  assert(vehicleProfileSetupMode && canTxAdministrativeHold && webTaskStarts == 1);
  assert(!lastParkAllQuiesced && canMaintenanceObservedCanRuntime);

  // 情形 C (partial_init_quiesced): CAN A 成功、TWAI install 成功但 start 失败，随后卸载确认
  resetBoot();
  mockMcpInitOk = true;
  mockTwaiStart = ESP_FAIL;
  runBootBlock();
  assert(vehicleProfileSetupMode && canTxAdministrativeHold && webTaskStarts == 1);
  assert(lastParkReason == MCP2518FD_PARK_CAN_B_INIT_FAILED && lastParkAllQuiesced);
  assert(canMaintenanceObservedCanRuntime && !canTwaiNeverInstalledOnBoot && canTwaiUninstalledConfirmed);
  assert(!mcpReady && !twaiReady);

  // 情形 D (partial_init_quiesced): CAN A 成功、TWAI install 直接失败 -> canTwaiNeverInstalledOnBoot 保持 true
  resetBoot();
  mockMcpInitOk = true;
  mockTwaiInstall = ESP_FAIL;
  runBootBlock();
  assert(lastParkReason == MCP2518FD_PARK_CAN_B_INIT_FAILED && lastParkAllQuiesced);
  assert(canMaintenanceObservedCanRuntime && canTwaiNeverInstalledOnBoot && !canTwaiUninstalledConfirmed);

  // 情形 E (stop_unconfirmed): TWAI install 成功、start 失败且 uninstall 亦失败 -> 双标志均为 false，allQuiesced==false
  resetBoot();
  mockMcpInitOk = true;
  mockTwaiStart = ESP_FAIL;
  mockTwaiUninstall = ESP_FAIL;
  runBootBlock();
  assert(lastParkReason == MCP2518FD_PARK_CAN_B_INIT_FAILED && !lastParkAllQuiesced);
  assert(canMaintenanceObservedCanRuntime && !canTwaiNeverInstalledOnBoot && !canTwaiUninstalledConfirmed);
  return 0;
}
'''
        )
        compile_and_run_cpp(code, ["-DT2CAN_CAN_A_FD=1"])

    def test_profile_setup_backend_dual_build_host(self):
        script = ROOT / "tests" / "test_profile_setup_backend_host.py"
        with tempfile.TemporaryDirectory(prefix="t2can-dual-setup-") as tmpdir:
            tmp = Path(tmpdir)
            for fd_val in ("0", "1"):
                wrapper = tmp / f"cxx_fd{fd_val}.sh"
                wrapper.write_text(
                    f'#!/bin/sh\nexec {CXX} -DT2CAN_CAN_A_FD={fd_val} "$@"\n',
                    encoding="utf-8",
                )
                wrapper.chmod(0o755)
                env = os.environ.copy()
                env["PYTHONDONTWRITEBYTECODE"] = "1"
                env["PYTHONPATH"] = str(ROOT / "tests")
                env["TMPDIR"] = tmpdir
                env["CXX"] = str(wrapper)
                subprocess.run([os.sys.executable, "-B", str(script)], env=env, check=True, timeout=20)

    def test_mcp2518fd_driver_full_spi_silicon_simulation_host(self):
        with tempfile.TemporaryDirectory(prefix="t2can-fd-silicon-sim-") as tmpdir:
            tmp = Path(tmpdir)
            (tmp / "freertos").mkdir()
            (tmp / "Arduino.h").write_text(
                r'''#pragma once
#include <stdint.h>
#include <stddef.h>
constexpr int OUTPUT = 1, INPUT = 0, INPUT_PULLUP = 2, LOW = 0, HIGH = 1;
extern uint64_t gFakeTimeUs;
extern int gPin9Touched, gPin3Touched;
inline uint32_t millis() { return static_cast<uint32_t>(gFakeTimeUs / 1000ULL); }
inline void delay(uint32_t ms) { gFakeTimeUs += static_cast<uint64_t>(ms) * 1000ULL; }
inline void delayMicroseconds(uint32_t us) { gFakeTimeUs += static_cast<uint64_t>(us); }
inline void pinMode(int pin, int) {
  if (pin == 9) ++gPin9Touched;
  if (pin == 3) ++gPin3Touched;
}
inline void digitalWrite(int pin, int) {
  if (pin == 9) ++gPin9Touched;
  if (pin == 3) ++gPin3Touched;
}
''',
                encoding="utf-8",
            )
            (tmp / "SPI.h").write_text(
                r'''#pragma once
#include <stdint.h>
#include <stddef.h>
constexpr int MSBFIRST = 1, SPI_MODE0 = 0;
struct SPISettings {
  uint32_t hz;
  SPISettings(uint32_t c = 0, int = 0, int = 0) : hz(c) {}
};
extern void simSpiTransfer(const uint8_t *tx, uint8_t *rx, uint32_t len);
class SPIClass {
 public:
  int beginCalls = 0, endCalls = 0;
  void begin(int, int, int, int) { ++beginCalls; }
  void end() { ++endCalls; }
  void beginTransaction(const SPISettings &) {}
  void endTransaction() {}
  void transferBytes(const uint8_t *tx, uint8_t *rx, uint32_t len) { simSpiTransfer(tx, rx, len); }
};
extern SPIClass SPI;
''',
                encoding="utf-8",
            )
            (tmp / "esp_timer.h").write_text(
                "#pragma once\n#include <stdint.h>\nextern uint64_t gFakeTimeUs;\ninline int64_t esp_timer_get_time() { return static_cast<int64_t>(gFakeTimeUs); }\n",
                encoding="utf-8",
            )
            (tmp / "freertos" / "FreeRTOS.h").write_text(
                r'''#pragma once
#include <stdint.h>
using TickType_t = uint32_t;
using BaseType_t = int;
using portMUX_TYPE = int;
constexpr BaseType_t pdTRUE = 1, pdFALSE = 0;
constexpr portMUX_TYPE portMUX_INITIALIZER_UNLOCKED = 0;
#define pdMS_TO_TICKS(ms) (static_cast<TickType_t>(ms))
inline void portENTER_CRITICAL(portMUX_TYPE *) {}
inline void portEXIT_CRITICAL(portMUX_TYPE *) {}
''',
                encoding="utf-8",
            )
            (tmp / "freertos" / "semphr.h").write_text(
                r'''#pragma once
#include <freertos/FreeRTOS.h>
using SemaphoreHandle_t = void *;
inline SemaphoreHandle_t xSemaphoreCreateMutex() { static int m = 1; return &m; }
inline void vSemaphoreDelete(SemaphoreHandle_t) {}
inline BaseType_t xSemaphoreTake(SemaphoreHandle_t, TickType_t) { return pdTRUE; }
inline void xSemaphoreGive(SemaphoreHandle_t) {}
''',
                encoding="utf-8",
            )
            (tmp / "mcp2515.h").write_text(
                r'''#pragma once
#include <stdint.h>
enum CAN_SPEED { CAN_500KBPS = 1 };
enum CAN_CLOCK { MCP_16MHZ = 1 };
struct can_frame {
  uint32_t can_id;
  uint8_t can_dlc;
  uint8_t data[8];
};
class MCP2515 {
 public:
  enum ERROR { ERROR_OK = 0, ERROR_FAIL = 1, ERROR_ALLTXBUSY = 2, ERROR_NOMSG = 4 };
  static constexpr uint8_t EFLG_EWARN = 0x01, EFLG_RXWAR = 0x02, EFLG_TXWAR = 0x04;
  static constexpr uint8_t EFLG_RXEP = 0x08, EFLG_TXEP = 0x10, EFLG_TXBO = 0x20;
  static constexpr uint8_t EFLG_RX0OVR = 0x40, EFLG_RX1OVR = 0x80;
};
''',
                encoding="utf-8",
            )

            sim_cpp = r'''
#include <Arduino.h>
#include <SPI.h>
#include <cassert>
#include <cstring>
#include <vector>

bool gPassive = true;
bool canUsbPassive() { return gPassive; }

#define T2CAN_CAN_A_FD 1
#include "mcp2518fd_can_a.h"

uint64_t gFakeTimeUs = 1000ULL;
int gPin9Touched = 0, gPin3Touched = 0;
SPIClass SPI;

// 真实 MCP2518FD 硅片寄存器与 2KB Message RAM 硬件行为仿真器
struct SiliconSim {
  uint32_t sysclkHz = 40000000u;
  uint32_t cicon = (0x04u << 21u);
  uint32_t nbtcfg = 0u;
  uint32_t tscon = 0u;
  uint64_t tbcAnchorUs = 1000ULL;
  uint32_t tbcBase = 0u;
  uint32_t ciint = 0u;
  uint32_t trec = 0x00200000u; // 复位 Configuration 态默认 TXBO=1
  uint32_t tefcon = 0u, txqcon = 0u;
  uint32_t fifocon1 = 0u, fifosta1 = 0u, fifoua1 = 0u;
  uint32_t fifocon2 = 0u, fifosta2 = 0x01u, fifoua2 = 0u;
  uint32_t fltcon0 = 0u, fltobj0 = 0u, mask0 = 0u;
  uint32_t osc = MCP2518FD_OSC_OSCRDY | MCP2518FD_OSC_CLKODIV_10;
  uint32_t iocon = 0x03030003u;
  uint32_t crcReg = 0u;
  uint32_t ecccon = 0u, eccsta = 0u;
  uint32_t devid = 0x00000010u;
  uint8_t ram[MCP2518FD_RAM_SIZE] = {};

  bool refuseConfigTransition = false;
  bool corruptInitialUa2OnExitConfig = false;
  bool injectNextWriteCrcErr = false;
  uint32_t injectEccStaOnNextRamRead = 0u;
  int spiResetCmdCount = 0;
  int txReqSetCount = 0;
  int errata5Violations = 0;
  std::vector<std::vector<uint8_t>> rxQueue;

  void resetPowerOn(uint32_t clkHz) {
    *this = SiliconSim{};
    sysclkHz = clkHz;
    tbcAnchorUs = gFakeTimeUs;
  }

  uint8_t opmod() const { return mcp2518fdOpmodPure(cicon); }

  uint32_t currentTbc() const {
    if ((tscon & MCP2518FD_TSCON_TBCEN) == 0u || opmod() == MCP2518FD_MODE_CONFIG) {
      return tbcBase;
    }
    const uint32_t pre = (tscon & 0x3FFu) + 1u;
    const uint64_t dtUs = gFakeTimeUs - tbcAnchorUs;
    const uint64_t ticks = (dtUs * static_cast<uint64_t>(sysclkHz)) / (1000000ULL * pre);
    return tbcBase + static_cast<uint32_t>(ticks);
  }

  void syncRxHead() {
    if (!rxQueue.empty() && opmod() != MCP2518FD_MODE_CONFIG) {
      fifosta1 |= MCP2518FD_FIFOSTA_TFNRFNIF;
      memcpy(ram + fifoua1, rxQueue.front().data(), 16u);
    } else {
      fifosta1 &= ~MCP2518FD_FIFOSTA_TFNRFNIF;
    }
  }

  uint32_t readReg32(uint16_t addr) {
    switch (addr) {
      case MCP2518FD_REG_CICON: return cicon;
      case MCP2518FD_REG_CINBTCFG: return nbtcfg;
      case MCP2518FD_REG_CITBC: return currentTbc();
      case MCP2518FD_REG_CITSCON: return tscon;
      case MCP2518FD_REG_CIINT: return ciint;
      case MCP2518FD_REG_CITREC: return trec;
      case MCP2518FD_REG_CIFIFOCON1: return fifocon1;
      case MCP2518FD_REG_CIFIFOSTA1: syncRxHead(); return fifosta1;
      // 关键硅片真值：在 Configuration (0x04) 下 CiFIFOUA1/2 恒返回 0x000，退出 0x04 后才有效！
      case MCP2518FD_REG_CIFIFOUA1: return (opmod() == MCP2518FD_MODE_CONFIG) ? 0u : fifoua1;
      case MCP2518FD_REG_CIFIFOCON2: return fifocon2;
      case MCP2518FD_REG_CIFIFOSTA2: return fifosta2;
      case MCP2518FD_REG_CIFIFOUA2: return (opmod() == MCP2518FD_MODE_CONFIG) ? 0u : fifoua2;
      case MCP2518FD_REG_CIFLTCON0: return fltcon0;
      case MCP2518FD_REG_OSC: return osc;
      case MCP2518FD_REG_IOCON: return iocon;
      case MCP2518FD_REG_CRC: return crcReg;
      case MCP2518FD_REG_ECCCON: return ecccon;
      case MCP2518FD_REG_ECCSTA: return eccsta;
      case MCP2518FD_REG_DEVID: return devid;
      default: return 0u;
    }
  }

  void applyCiConWrite(uint32_t val) {
    const uint8_t prevMode = opmod();
    const uint8_t req = mcp2518fdReqopPure(val);
    uint8_t nextMode = req;
    if (req == MCP2518FD_MODE_CONFIG && refuseConfigTransition) {
      nextMode = prevMode;
    }
    cicon = (val & ~(0x07u << 21u)) | (static_cast<uint32_t>(nextMode) << 21u);
    if (prevMode == MCP2518FD_MODE_CONFIG && nextMode != MCP2518FD_MODE_CONFIG) {
      // 模拟真实硬件在离开 Configuration 模式瞬间计算装填 FIFO RAM 基址并清除默认假 TXBO
      fifoua1 = 0x000u;
      fifoua2 = corruptInitialUa2OnExitConfig ? 0x100u : 0x200u;
      fifosta2 = MCP2518FD_FIFOSTA_TFNRFNIF;
      trec = 0u;
      tbcAnchorUs = gFakeTimeUs;
      syncRxHead();
    } else if (nextMode == MCP2518FD_MODE_CONFIG) {
      fifoua1 = 0u;
      fifoua2 = 0u;
      trec = 0x00200000u;
    }
  }

  void writeRegBytes(uint16_t addr, const uint8_t *data, size_t n) {
    if (addr <= 0xE06u && (addr + n) > 0xE06u) {
      ++errata5Violations;
    }
    if (n == 4u) {
      const uint32_t v = mcp2518fdGetLe32Pure(data);
      switch (addr) {
        case MCP2518FD_REG_CICON: applyCiConWrite(v); return;
        case MCP2518FD_REG_CINBTCFG: nbtcfg = v; return;
        case MCP2518FD_REG_CITBC: tbcBase = v; tbcAnchorUs = gFakeTimeUs; return;
        case MCP2518FD_REG_CITSCON: tscon = v; tbcAnchorUs = gFakeTimeUs; return;
        case MCP2518FD_REG_CIINT: ciint = v; return;
        case MCP2518FD_REG_CITEFCON: tefcon = v; return;
        case MCP2518FD_REG_CITXQCON: txqcon = v; return;
        case MCP2518FD_REG_CIFIFOCON1: fifocon1 = v; return;
        case MCP2518FD_REG_CIFIFOCON2: fifocon2 = v; return;
        case MCP2518FD_REG_CIFLTCON0: fltcon0 = v; return;
        case MCP2518FD_REG_CIFLTOBJ0: fltobj0 = v; return;
        case MCP2518FD_REG_CIMASK0: mask0 = v; return;
        case MCP2518FD_REG_OSC: osc = (v & 0xFFu) | MCP2518FD_OSC_OSCRDY; return;
        case MCP2518FD_REG_CRC: crcReg = (crcReg & MCP2518FD_CRC_ERR_MASK) | (v & ~MCP2518FD_CRC_ERR_MASK); return;
        default: break;
      }
    }
    if (addr == MCP2518FD_REG_IOCON && n == 2u) {
      iocon = (iocon & 0xFFFF0000u) | static_cast<uint32_t>(data[0]) | (static_cast<uint32_t>(data[1]) << 8u);
      return;
    }
    if (n == 1u) {
      const uint8_t b = data[0];
      if (addr == MCP2518FD_REG_IOCON_PM_BYTE) {
        iocon = (iocon & 0x00FFFFFFu) | (static_cast<uint32_t>(b) << 24u);
      } else if (addr == MCP2518FD_REG_ECCCON) {
        ecccon = b;
      } else if (addr == MCP2518FD_REG_ECCSTA_IF_BYTE) {
        eccsta &= ~(MCP2518FD_ECCSTA_ERR_MASK & (~static_cast<uint32_t>(b)));
      } else if (addr == MCP2518FD_REG_CRC_IF_BYTE) {
        if ((b & 0x03u) == 0u) crcReg &= ~MCP2518FD_CRC_ERR_MASK;
      } else if (addr == MCP2518FD_REG_CIFIFOSTA1_FLAG_BYTE) {
        if ((b & MCP2518FD_FIFOSTA_RXOVIF) == 0u) fifosta1 &= ~MCP2518FD_FIFOSTA_RXOVIF;
      } else if (addr == MCP2518FD_REG_CIFIFOCON1_CMD_BYTE) {
        if ((b & MCP2518FD_FIFOCON_BYTE1_FRESET) != 0u) {
          fifoua1 = 0u;
          rxQueue.clear();
        } else if ((b & MCP2518FD_FIFOCON_BYTE1_UINC) != 0u) {
          if (!rxQueue.empty()) rxQueue.erase(rxQueue.begin());
          fifoua1 = (fifoua1 + 16u) & 0x1FFu;
          syncRxHead();
        }
      } else if (addr == MCP2518FD_REG_CIFIFOCON2_CMD_BYTE) {
        if ((b & MCP2518FD_FIFOCON_BYTE1_FRESET) != 0u) {
          fifoua2 = (opmod() == MCP2518FD_MODE_CONFIG) ? 0u : 0x200u;
        } else if ((b & 0x02u) != 0u) {
          ++txReqSetCount;
          fifoua2 = 0x200u + (((fifoua2 - 0x200u) + 16u) & 0x7Fu);
        }
      }
    }
  }
} gSim;

void simSpiTransfer(const uint8_t *tx, uint8_t *rx, uint32_t len) {
  memset(rx, 0, len);
  gFakeTimeUs += 10ULL;
  if (len == 2u && tx[0] == 0x00u && tx[1] == 0x00u) {
    ++gSim.spiResetCmdCount;
    gSim.cicon = (0x04u << 21u);
    gSim.trec = 0x00200000u;
    gSim.fifoua1 = gSim.fifoua2 = 0u;
    return;
  }
  const uint8_t cmd = static_cast<uint8_t>(tx[0] >> 4u);
  const uint16_t addr = static_cast<uint16_t>(((tx[0] & 0x0Fu) << 8u) | tx[1]);
  if (cmd == 0x02u && len == 6u) { // WRITE (wake OSC)
    gSim.writeRegBytes(addr, tx + 2u, 4u);
    return;
  }
  if (cmd == 0x0Bu && len >= 5u) { // READ_CRC
    const size_t nBytes = len - 5u;
    const uint8_t expectedLen = mcp2518fdAddrInRamPure(addr) ? static_cast<uint8_t>(nBytes >> 2u) : static_cast<uint8_t>(nBytes);
    assert(tx[2] == expectedLen);
    if (mcp2518fdAddrInRamPure(addr)) {
      memcpy(rx + 3u, gSim.ram + (addr - MCP2518FD_RAM_BASE), nBytes);
      if (gSim.injectEccStaOnNextRamRead != 0u) {
        gSim.eccsta = gSim.injectEccStaOnNextRamRead;
        gSim.injectEccStaOnNextRamRead = 0u;
      }
    } else {
      assert(nBytes == 4u);
      mcp2518fdPutLe32Pure(rx + 3u, gSim.readReg32(addr));
    }
    uint16_t crc = mcp2518fdCrc16Pure(tx, 3u);
    crc = mcp2518fdCrc16UpdatePure(crc, rx + 3u, nBytes);
    rx[3u + nBytes] = static_cast<uint8_t>(crc >> 8u);
    rx[4u + nBytes] = static_cast<uint8_t>(crc & 0xFFu);
    return;
  }
  if (cmd == 0x0Au && len >= 6u) { // WRITE_CRC
    const size_t nBytes = len - 5u;
    const uint16_t expectedCrc = mcp2518fdCrc16Pure(tx, 3u + nBytes);
    const uint16_t gotCrc = static_cast<uint16_t>((tx[3u + nBytes] << 8u) | tx[4u + nBytes]);
    if (expectedCrc != gotCrc || gSim.injectNextWriteCrcErr) {
      gSim.injectNextWriteCrcErr = false;
      gSim.crcReg |= MCP2518FD_CRC_CRCERRIF;
      return;
    }
    if (mcp2518fdAddrInRamPure(addr)) {
      memcpy(gSim.ram + (addr - MCP2518FD_RAM_BASE), tx + 3u, nBytes);
    } else {
      gSim.writeRegBytes(addr, tx + 3u, nBytes);
    }
    return;
  }
  if (cmd == 0x0Cu && len == 5u) { // WRITE_SAFE
    const uint16_t expectedCrc = mcp2518fdCrc16Pure(tx, 3u);
    const uint16_t gotCrc = static_cast<uint16_t>((tx[3] << 8u) | tx[4]);
    if (expectedCrc != gotCrc) {
      gSim.crcReg |= MCP2518FD_CRC_CRCERRIF;
      return;
    }
    gSim.writeRegBytes(addr, tx + 2u, 1u);
    return;
  }
  assert(false && "Unexpected SPI command format");
}

int main() {
  // 1) 40 MHz 实板硅片初始化（验证 Config 态 CiFIFOUA2==0x000 不误杀，退出 Config 后核验 0x200 通过）
  {
    Mcp2518fdCanA drv(MCP2518FD_PIN_CS, MCP2518FD_SPI_CLOCK_HZ, &SPI);
    gSim.resetPowerOn(40000000u);
    gPassive = true;
    assert(drv.initChecked(true));
    auto snap = drv.snapshotDiagnostics();
    assert(snap.initialized && snap.calibrated);
    assert(snap.nominalSysclkHz == 40000000u && snap.cachedCiNbtcfg == MCP2518FD_NBTCFG_500K_40MHZ);
    assert(snap.lastKnownOpmod == MCP2518FD_MODE_LISTEN_ONLY);
    assert(gSim.spiResetCmdCount == 1 && gSim.errata5Violations == 0);
    assert(gPin9Touched == 0 && gPin3Touched == 0);
  }

  // 2) 20 MHz 实板硅片初始化 + 退出 Config 后若 CiFIFOUA2 异常则立即 Fail-Closed 退回 Config(0x04)
  {
    Mcp2518fdCanA drv(MCP2518FD_PIN_CS, MCP2518FD_SPI_CLOCK_HZ, &SPI);
    gSim.resetPowerOn(20000000u);
    assert(drv.initChecked(true));
    assert(drv.snapshotDiagnostics().nominalSysclkHz == 20000000u);
    assert(drv.snapshotDiagnostics().cachedCiNbtcfg == MCP2518FD_NBTCFG_500K_20MHZ);

    gSim.corruptInitialUa2OnExitConfig = true;
    assert(!drv.initChecked(true));
    assert(drv.snapshotDiagnostics().lastInitFailStage == MCP2518FD_STAGE_FIFO_FILTER_VERIFY_FAIL);
    assert(gSim.opmod() == MCP2518FD_MODE_CONFIG);
  }

  // 3) 16 MHz 错误晶振必须 Fail-Closed；预复位无法进入 Config(0x04) 时严禁发送 0x00 0x00 SPI RESET！
  {
    Mcp2518fdCanA drv16(MCP2518FD_PIN_CS, MCP2518FD_SPI_CLOCK_HZ, &SPI);
    gSim.resetPowerOn(16000000u);
    assert(!drv16.initChecked(true));
    assert(drv16.snapshotDiagnostics().lastInitFailStage == MCP2518FD_STAGE_CLOCK_CALIBRATION_FAIL);
    assert(gSim.opmod() == MCP2518FD_MODE_CONFIG);

    Mcp2518fdCanA drvStuck(MCP2518FD_PIN_CS, MCP2518FD_SPI_CLOCK_HZ, &SPI);
    gSim.resetPowerOn(40000000u);
    gSim.cicon = (MCP2518FD_MODE_LISTEN_ONLY << 21u);
    gSim.refuseConfigTransition = true;
    assert(!drvStuck.initChecked(true));
    assert(gSim.spiResetCmdCount == 0); // 绝未盲发 0x00 0x00！
    assert(drvStuck.snapshotDiagnostics().lastInitFailStage == MCP2518FD_STAGE_PRE_RESET_CONFIG_TIMEOUT);
    assert(!drvStuck.quiesce(true));
    assert(!drvStuck.isSpiStarted());
  }

  // 4) RX 首槽 FDF=1 自动丢弃并在同一次 readMessage 返回次槽合法帧；SEC 单比特 ECC 立即停机并报告 EFLG_TXBO
  {
    Mcp2518fdCanA drv(MCP2518FD_PIN_CS, MCP2518FD_SPI_CLOCK_HZ, &SPI);
    gSim.resetPowerOn(40000000u);
    gPassive = false;
    assert(drv.initChecked(false));
    assert(drv.getErrorFlags() == 0u);

    std::vector<uint8_t> fdRaw(16u, 0u);
    mcp2518fdPutLe32Pure(fdRaw.data(), 0x111u);
    mcp2518fdPutLe32Pure(fdRaw.data() + 4u, MCP2518FD_OBJ_FLAGS_FDF | 8u);

    can_frame expectedValid = {0x229u, 4u, {0xCAu, 0xFEu, 0xBAu, 0xBEu}};
    std::vector<uint8_t> validRaw(16u, 0u);
    assert(mcp2518fdEncodeTxObjectPure(expectedValid, validRaw.data()));

    gSim.rxQueue.push_back(fdRaw);
    gSim.rxQueue.push_back(validRaw);
    gSim.syncRxHead();

    can_frame out = {};
    assert(drv.readMessage(&out) == MCP2515::ERROR_OK);
    assert(out.can_id == 0x229u && out.can_dlc == 4u && out.data[0] == 0xCAu && out.data[3] == 0xBEu);
    assert(drv.snapshotDiagnostics().fdfRejectedCount == 1u);

    // 注入 SEC 单比特 ECC 错误：绝不送入业务层、立即退回 Config(0x04)，且 getErrorFlags() 必报 EFLG_TXBO
    gSim.rxQueue.push_back(validRaw);
    gSim.syncRxHead();
    gSim.injectEccStaOnNextRamRead = MCP2518FD_ECCSTA_SECIF | (0x410u << 16u);
    assert(drv.readMessage(&out) == MCP2515::ERROR_FAIL);
    assert(gSim.opmod() == MCP2518FD_MODE_CONFIG);
    assert(drv.snapshotDiagnostics().eccSecCount == 1u && drv.snapshotDiagnostics().lastEccErrAddr == 0x410u);
    assert((drv.getErrorFlags() & MCP2515::EFLG_TXBO) != 0u);
  }

  // 5) TX 期间若 WRITE_CRC 检出芯片侧 CRCERRIF，绝不置位 TXREQ 并立即切入 Config(0x04)
  {
    Mcp2518fdCanA drv(MCP2518FD_PIN_CS, MCP2518FD_SPI_CLOCK_HZ, &SPI);
    gSim.resetPowerOn(40000000u);
    gPassive = false;
    assert(drv.initChecked(false));
    can_frame txf = {0x3FDu, 8u, {1, 2, 3, 4, 5, 6, 7, 8}};
    assert(drv.sendMessage(&txf) == MCP2515::ERROR_OK);
    assert(gSim.txReqSetCount == 1);

    gSim.injectNextWriteCrcErr = true;
    assert(drv.sendMessage(&txf) == MCP2515::ERROR_FAIL);
    assert(gSim.txReqSetCount == 1); // 严格未新增任何 TXREQ！
    assert(gSim.opmod() == MCP2518FD_MODE_CONFIG);
    assert(drv.snapshotDiagnostics().spiCrcErrorCount >= 1u);
  }

  return 0;
}
'''
            src = tmp / "sim_test.cpp"
            exe = tmp / "sim_test"
            src.write_text(sim_cpp, encoding="utf-8")
            subprocess.run(
                [
                    CXX,
                    "-std=c++17",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    "-Werror=parentheses",
                    f"-I{tmp}",
                    f"-I{ROOT}",
                    str(src),
                    "-o",
                    str(exe),
                ],
                check=True,
            )
            subprocess.run([str(exe)], check=True, timeout=15)

    def test_fd_usb_mode_service_single_owner_rollback_and_self_heal_host(self):
        usb_text = (ROOT / "can_usb_logger.h").read_text(encoding="utf-8")
        core_text = (ROOT / "can_core.h").read_text(encoding="utf-8")
        rt_text = (ROOT / "can_runtime.h").read_text(encoding="utf-8")
        extracted = (
            extract_c_function(usb_text, "canUsbPassive")
            + extract_c_function(usb_text, "canUsbTxHeld")
            + extract_c_function(core_text, "canMaintenanceActive")
            + extract_c_function(core_text, "setCanTxAdministrativeHold")
            + extract_c_function(rt_text, "recoveryTwaiInstallFresh")
            + extract_c_function(rt_text, "recoveryTwaiFullReinit")
            + extract_c_function(rt_text, "recoveryStopCanTasksChecked")
            + extract_c_function(rt_text, "canUsbModeService")
            + extract_c_function(rt_text, "canUsbRequestMode")
        )
        code = (
            r'''
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <vector>

#define T2CAN_CAN_A_FD 1
#include "mcp2518fd_can_a_pure.h"

using esp_err_t = int;
using gpio_num_t = int;
using TaskHandle_t = void *;
constexpr int ESP_OK = 0, ESP_FAIL = -1, ESP_ERR_INVALID_ARG = 0x102, ESP_ERR_INVALID_STATE = 0x103;
constexpr int pdTRUE = 1, portMAX_DELAY = 10000;
constexpr int CAN_TX = 7, CAN_RX = 6, INPUT = 0;
constexpr int TWAI_MODE_LISTEN_ONLY = 2, TWAI_MODE_NORMAL = 0;
constexpr int TWAI_STATE_RUNNING = 0, TWAI_STATE_STOPPED = 1, TWAI_STATE_BUS_OFF = 2, TWAI_STATE_RECOVERING = 3;
constexpr uint32_t TWAI_TX_QUEUE_LEN = 16;
constexpr uint32_t TWAI_ALERT_TX_FAILED = 1, TWAI_ALERT_ERR_PASS = 2, TWAI_ALERT_BUS_ERROR = 4;
constexpr uint32_t TWAI_ALERT_BUS_OFF = 8, TWAI_ALERT_RX_DATA = 16, TWAI_ALERT_RX_QUEUE_FULL = 32;
constexpr uint32_t RECOVERY_TWAI_WAIT_MS = 1800;
constexpr uint32_t RECOVERY_TASK_STOP_SETTLE_MS = 50;
#define TWAI_GENERAL_CONFIG_DEFAULT(tx, rx, mode) {mode, 0, 0}
#define TWAI_TIMING_CONFIG_500KBITS() {500}
#define TWAI_FILTER_CONFIG_ACCEPT_ALL() {0}
#define pdMS_TO_TICKS(x) (x)
#define T2CAN_SERIAL_PRINTF(...) ((void)0)
#define T2CAN_SERIAL_PRINTLN(...) ((void)0)

struct twai_general_config_t { int mode; int rx_queue_len; int tx_queue_len; };
struct twai_timing_config_t { int kbps; };
struct twai_filter_config_t { int f; };
struct twai_status_info_t { int state; };
const char *esp_err_to_name(esp_err_t) { return "ERR"; }
void canTwaiResetErrorAlertWindow() {}

enum Mcp2518fdBootParkReason : uint8_t {
  MCP2518FD_PARK_NONE = 0u,
  MCP2518FD_PARK_RECOVERY_UNQUIESCED = 4u,
};

bool canUsbPassiveMode = true, canUsbTransitionHeld = false, canUsbModePending = false;
bool canUsbModeResult = false, canUsbModeFinished = false;
bool canFdModeHoldLatched = false, canUsbModeInFlight = false, canUsbModeCancelled = false;
bool canTxAdministrativeRequested = false;
volatile bool canTxAdministrativeHold = true;
bool canMaintenanceRequested = false, canSubsystemBusy = false, canTasksStopping = false;
bool canTaskMcpQuiesced = false, canTaskTwaiQuiesced = false;
bool mcpReady = true, twaiReady = true, mcpSpiStarted = true;
bool vehicleProfileSetupMode = false, vehicleProfileNvsError = false;
bool canTwaiNeverInstalledOnBoot = false, canTwaiUninstalledConfirmed = false;
bool recoveryTasksLastQuiesced = true;
int canTxBarrierMutex = 1;
TaskHandle_t canSupervisorHandle = (TaskHandle_t)1;
TaskHandle_t canTaskMcpHandle = (TaskHandle_t)2;
TaskHandle_t canTaskTwaiHandle = (TaskHandle_t)3;
uint32_t canUsbControllerEpoch = 0, lastCanAFrameMs = 100, lastCanBFrameMs = 100, canInitTime = 0;
uint32_t canTaskMcpHeartbeatMs = 10, canTaskTwaiHeartbeatMs = 10;
int canTaskMcpDiagnostics = 0, canTaskTwaiDiagnostics = 0;
void canTaskDiagnosticsResetPure(int &) {}

uint32_t now = 0;
bool locked = false, lockSuccess = true, failSecondLockInService = false;
int lockTakesInService = 0;
bool taskProgress = true, aSuccess = true, bSuccess = true, taskStartSuccess = true;
bool saveFalseSuccess = true, saveTrueSuccess = true, persistedPassive = true;
int saveCalls = 0;
bool serviceProgress = true, inService = false;

// 真实 ESP-IDF 5.5.5 TWAI + MCP2518FD 物理硬件状态仿真（含 g_twai_objs[0]==NULL 返回 ESP_ERR_INVALID_ARG）
uint8_t hwCanAOpmod = MCP2518FD_MODE_LISTEN_ONLY;
int hwTwaiMode = TWAI_MODE_LISTEN_ONLY;
bool hwTwaiInstalled = true;
int hwTwaiState = TWAI_STATE_RUNNING;
int recoveringPollsRemaining = 0;
int quiesceCalls = 0, twaiStopCalls = 0, twaiUninstallCalls = 0, deletedTasks = 0;
int txPinInputCalls = 0, rxPinInputCalls = 0, parkReasonRecorded = 0;
bool probeReentrancyDuringService = false;
bool reentrantCallResult = true;

struct MockFdCanA {
  bool quiesce(bool) {
    ++quiesceCalls;
    hwCanAOpmod = MCP2518FD_MODE_CONFIG;
    return true;
  }
  bool isSpiStarted() const { return true; }
  void recordInPlaceSafePark(Mcp2518fdBootParkReason r, bool) { parkReasonRecorded = (int)r; }
} Can_A;

uint32_t millis() { return now; }
void delay(int ms) { now += (uint32_t)ms; }
int xSemaphoreTake(int, int) {
  if (inService) {
    ++lockTakesInService;
    if (failSecondLockInService && lockTakesInService == 1) return 0;
  }
  if (!lockSuccess) return 0;
  assert(!locked);
  locked = true;
  return pdTRUE;
}
void xSemaphoreGive(int) {
  assert(locked);
  locked = false;
}
void vTaskDelete(TaskHandle_t) {
  assert((!canTaskMcpHandle || canTaskMcpQuiesced) && (!canTaskTwaiHandle || canTaskTwaiQuiesced));
  ++deletedTasks;
}
bool canUsbSaveMode(bool p) {
  ++saveCalls;
  if (!p && !saveFalseSuccess) return false;
  if (p && !saveTrueSuccess) return false;
  persistedPassive = p;
  return true;
}
void invalidateCanTxStateForFullRecovery() { assert(canTxAdministrativeHold); }
bool recoveryMcpColdInit() {
  mcpReady = aSuccess;
  if (aSuccess) {
    hwCanAOpmod = canUsbPassiveMode ? MCP2518FD_MODE_LISTEN_ONLY : MCP2518FD_MODE_NORMAL_CAN20;
  }
  return aSuccess;
}
bool flipPassiveDuringTaskStart = false;
bool injectRecoveringOnTaskStart = false;
bool recoveryStartCanTasks() {
  assert(!canTasksStopping);
  if (taskStartSuccess) {
    canTaskMcpHandle = (TaskHandle_t)2;
    canTaskTwaiHandle = (TaskHandle_t)3;
    if (flipPassiveDuringTaskStart) {
      __atomic_store_n(&canUsbPassiveMode, true, __ATOMIC_RELEASE);
    }
    if (injectRecoveringOnTaskStart) {
      hwTwaiState = TWAI_STATE_RECOVERING;
      recoveringPollsRemaining = 2;
    }
  }
  return taskStartSuccess;
}
esp_err_t twai_get_status_info(twai_status_info_t *st) {
  // 对齐 ESP-IDF 5.5.5 libdriver.a 真值：未安装 (g_twai_objs[0]==NULL) 时返回 ESP_ERR_INVALID_ARG (0x102)
  if (!hwTwaiInstalled) return ESP_ERR_INVALID_ARG;
  if (hwTwaiState == TWAI_STATE_RECOVERING && recoveringPollsRemaining > 0) {
    --recoveringPollsRemaining;
    if (recoveringPollsRemaining == 0) hwTwaiState = TWAI_STATE_STOPPED;
  }
  st->state = hwTwaiState;
  return ESP_OK;
}
esp_err_t twai_driver_install(const twai_general_config_t *g, const twai_timing_config_t *, const twai_filter_config_t *) {
  if (hwTwaiInstalled) return ESP_ERR_INVALID_STATE;
  if (!bSuccess) return ESP_FAIL;
  hwTwaiInstalled = true;
  hwTwaiMode = g->mode;
  hwTwaiState = TWAI_STATE_STOPPED;
  return ESP_OK;
}
esp_err_t twai_start() {
  if (!hwTwaiInstalled || hwTwaiState != TWAI_STATE_STOPPED) return ESP_ERR_INVALID_STATE;
  hwTwaiState = TWAI_STATE_RUNNING;
  return ESP_OK;
}
esp_err_t twai_reconfigure_alerts(uint32_t, uint32_t *) { return ESP_OK; }
esp_err_t twai_initiate_recovery() {
  if (!hwTwaiInstalled || hwTwaiState != TWAI_STATE_BUS_OFF) return ESP_ERR_INVALID_STATE;
  hwTwaiState = TWAI_STATE_STOPPED;
  return ESP_OK;
}
esp_err_t twai_stop() {
  ++twaiStopCalls;
  if (!hwTwaiInstalled) return ESP_ERR_INVALID_ARG;
  if (hwTwaiState != TWAI_STATE_RUNNING) return ESP_ERR_INVALID_STATE;
  hwTwaiState = TWAI_STATE_STOPPED;
  return ESP_OK;
}
esp_err_t twai_driver_uninstall() {
  ++twaiUninstallCalls;
  // 对齐 ESP-IDF 5.5.5 libdriver.a 反汇编真值：g_twai_objs[0]==NULL 返回 0x102 (ESP_ERR_INVALID_ARG)
  if (!hwTwaiInstalled) return ESP_ERR_INVALID_ARG;
  if (hwTwaiState != TWAI_STATE_STOPPED && hwTwaiState != TWAI_STATE_BUS_OFF) return ESP_ERR_INVALID_STATE;
  hwTwaiInstalled = false;
  return ESP_OK;
}
void pinMode(int pin, int mode) {
  if (pin == CAN_TX && mode == INPUT) ++txPinInputCalls;
  if (pin == CAN_RX && mode == INPUT) ++rxPinInputCalls;
}
static void canUsbModeService();
static bool canUsbRequestMode(bool passive);
void vTaskDelay(int ticks) {
  now += (uint32_t)ticks;
  if (inService) {
    if (probeReentrancyDuringService) {
      probeReentrancyDuringService = false;
      // 此时 canUsbModeService 首行已将 canUsbModePending 清为 false，重入请求仍必须被原子拦截！
      reentrantCallResult = canUsbRequestMode(true);
    }
    if (taskProgress) {
      if (canTaskMcpHandle) canTaskMcpQuiesced = true;
      if (canTaskTwaiHandle) canTaskTwaiQuiesced = true;
    }
  } else if (serviceProgress && canUsbModePending) {
    inService = true;
    lockTakesInService = 0;
    canUsbModeService();
    inService = false;
  }
}

void resetFdModeSim() {
  canUsbPassiveMode = true;
  canUsbTransitionHeld = canUsbModePending = canUsbModeResult = canUsbModeFinished = false;
  canFdModeHoldLatched = canUsbModeInFlight = canUsbModeCancelled = false;
  canTxAdministrativeRequested = false;
  canTxAdministrativeHold = true;
  canMaintenanceRequested = canSubsystemBusy = canTasksStopping = false;
  canTaskMcpQuiesced = canTaskTwaiQuiesced = false;
  mcpReady = twaiReady = mcpSpiStarted = true;
  vehicleProfileSetupMode = vehicleProfileNvsError = false;
  canTwaiNeverInstalledOnBoot = canTwaiUninstalledConfirmed = false;
  recoveryTasksLastQuiesced = true;
  canTxBarrierMutex = 1;
  canSupervisorHandle = (TaskHandle_t)1;
  canTaskMcpHandle = (TaskHandle_t)2;
  canTaskTwaiHandle = (TaskHandle_t)3;
  canUsbControllerEpoch = now = 0;
  locked = false;
  lockSuccess = taskProgress = aSuccess = bSuccess = taskStartSuccess = true;
  failSecondLockInService = false;
  flipPassiveDuringTaskStart = false;
  injectRecoveringOnTaskStart = false;
  probeReentrancyDuringService = false;
  reentrantCallResult = true;
  saveFalseSuccess = saveTrueSuccess = persistedPassive = serviceProgress = true;
  saveCalls = 0;
  inService = false;
  hwCanAOpmod = MCP2518FD_MODE_LISTEN_ONLY;
  hwTwaiMode = TWAI_MODE_LISTEN_ONLY;
  hwTwaiInstalled = true;
  hwTwaiState = TWAI_STATE_RUNNING;
  recoveringPollsRemaining = 0;
  quiesceCalls = twaiStopCalls = twaiUninstallCalls = deletedTasks = 0;
  txPinInputCalls = rxPinInputCalls = parkReasonRecorded = 0;
}
'''
            + extracted
            + r'''
int main() {
  // 1) Critical 漏洞回归：请求 normal_can20 (passive=false) 时，Can_A(0x06)、TWAI(NORMAL) 及双任务均已启动，
  //    随后 canUsbSaveMode(false) 失败 -> 必须由唯一硬件所有者自动停下双任务、Can_A.quiesce(false)、
  //    twai_stop() + twai_driver_uninstall()、回滚 canUsbPassiveMode=true！
  resetFdModeSim();
  saveFalseSuccess = false;
  assert(!canUsbRequestMode(false));
  assert(canUsbPassive());
  assert(persistedPassive);
  assert(canTxAdministrativeHold && canUsbTransitionHeld && !canUsbModeInFlight);
  assert(!mcpReady && !twaiReady);
  assert(canTaskMcpHandle == nullptr && canTaskTwaiHandle == nullptr);
  assert(deletedTasks == 4); // 旧双任务停机删除 2 次 + 新启动的 Normal 双任务回退安全删除 2 次
  assert(quiesceCalls == 1 && hwCanAOpmod == MCP2518FD_MODE_CONFIG);
  assert(twaiStopCalls >= 1 && twaiUninstallCalls >= 1);
  assert(hwTwaiState != TWAI_STATE_RUNNING && !hwTwaiInstalled && canTwaiUninstalledConfirmed);
  assert(txPinInputCalls >= 1 && rxPinInputCalls >= 1);

  // 2) 真实 ESP-IDF 5.5.5 (ESP_ERR_INVALID_ARG) 自愈验证：
  //    步骤 1 已卸载 TWAI (hwTwaiInstalled==false, twai_driver_uninstall 返回 0x102 ESP_ERR_INVALID_ARG)，
  //    此时真实抽取的 recoveryTwaiFullReinit() 必须接纳已卸载态并成功重装恢复双路 Listen-Only！
  assert(!canUsbRequestMode(false));
  assert(canUsbRequestMode(true));
  assert(canUsbPassive() && persistedPassive);
  assert(mcpReady && twaiReady);
  assert(canTaskMcpHandle != nullptr && canTaskTwaiHandle != nullptr);
  assert(hwCanAOpmod == MCP2518FD_MODE_LISTEN_ONLY && hwTwaiMode == TWAI_MODE_LISTEN_ONLY);
  assert(hwTwaiInstalled && hwTwaiState == TWAI_STATE_RUNNING && !canTwaiUninstalledConfirmed);
  assert(!canUsbTransitionHeld && !canFdModeHoldLatched && !canTxAdministrativeRequested && canTxAdministrativeHold);

  // 3) 自愈恢复双路只听后，当 NVS 恢复正常 (saveFalseSuccess=true)，再次显式切入 normal_can20 必须成功且不残留假锁存
  saveFalseSuccess = true;
  assert(canUsbRequestMode(false));
  assert(!canUsbPassive() && !persistedPassive);
  assert(hwCanAOpmod == MCP2518FD_MODE_NORMAL_CAN20 && hwTwaiMode == TWAI_MODE_NORMAL);
  assert(!canUsbTransitionHeld && !canTxAdministrativeHold);

  // 4) 若处于 normal_can20 时切回 listen_only 遭遇 NVS 写失败 (saveTrueSuccess=false)：
  //    绝不能滞留 Normal 态！必须同样停任务、quiesce Can_A、停止并卸载 TWAI！
  saveTrueSuccess = false;
  assert(!canUsbRequestMode(true));
  assert(canUsbPassive() && canTxAdministrativeHold && canUsbTransitionHeld);
  assert(!mcpReady && !twaiReady && hwCanAOpmod == MCP2518FD_MODE_CONFIG && !hwTwaiInstalled);

  // 5) Can_A 失败但 TWAI 已进 Normal (!aOk && bOk)：必须将刚启动的 TWAI 停止并卸载！
  resetFdModeSim();
  aSuccess = false;
  bSuccess = true;
  assert(!canUsbRequestMode(false));
  assert(canUsbPassive() && !mcpReady && !twaiReady);
  assert(hwCanAOpmod == MCP2518FD_MODE_CONFIG && !hwTwaiInstalled && canTwaiUninstalledConfirmed);

  // 6) Can_A 已进 0x06 Normal 但 TWAI 失败 (aOk && !bOk)：必须将 Can_A 退回 Config(0x04)！
  resetFdModeSim();
  aSuccess = true;
  bSuccess = false;
  assert(!canUsbRequestMode(false));
  assert(canUsbPassive() && !mcpReady && !twaiReady && hwCanAOpmod == MCP2518FD_MODE_CONFIG);

  // 7) canTxBarrierMutex 在提交阶段超时：不死锁，且将已启动的双路 Normal 控制器全部停机卸载！
  resetFdModeSim();
  failSecondLockInService = true;
  assert(!canUsbRequestMode(false));
  assert(canUsbPassive() && canTxAdministrativeHold && !mcpReady && !twaiReady);
  assert(hwCanAOpmod == MCP2518FD_MODE_CONFIG && !hwTwaiInstalled && canTwaiUninstalledConfirmed);

  // 8) 任务 1000ms 未静默：严禁调用 vTaskDelete，严禁并发触碰 Can_A.quiesce / twai_stop！
  resetFdModeSim();
  taskProgress = false;
  assert(!canUsbRequestMode(false));
  assert(deletedTasks == 0 && quiesceCalls == 0 && twaiStopCalls == 0);
  assert(canUsbPassive() && canTxAdministrativeHold && parkReasonRecorded == MCP2518FD_PARK_RECOVERY_UNQUIESCED);

  // 9) 跨核并发重入与 5000ms 超时取消防护：
  //    a) canUsbModeService 执行中途 (canUsbModePending 已清零) 另一任务并发调 canUsbRequestMode 必须立即拒绝；
  resetFdModeSim();
  probeReentrancyDuringService = true;
  assert(canUsbRequestMode(false));
  assert(!reentrantCallResult);
  assert(!canUsbPassive() && !canTxAdministrativeHold);
  //    b) canSubsystemBusy==true 时调用 canUsbRequestMode 必须拒绝且不污染 canUsbPassiveMode；
  canSubsystemBusy = true;
  assert(!canUsbRequestMode(true));
  assert(!canUsbPassive());
  canSubsystemBusy = false;
  //    c) 5000ms 等待超时 (serviceProgress=false) 置位 canUsbModeCancelled=true，
  //       随后迟到的 canUsbModeService() 执行时必须自动将原 Normal 双路回退停机并释放 canUsbModeInFlight，再自愈成功！
  serviceProgress = false;
  assert(!canUsbRequestMode(true));
  assert(canUsbPassive() && canTxAdministrativeHold && canUsbModeCancelled && canUsbModeInFlight);
  inService = true;
  canUsbModeService();
  inService = false;
  assert(!canUsbModeInFlight && !mcpReady && !twaiReady && hwCanAOpmod == MCP2518FD_MODE_CONFIG && !hwTwaiInstalled);
  serviceProgress = true;
  assert(canUsbRequestMode(true));
  assert(mcpReady && twaiReady && hwCanAOpmod == MCP2518FD_MODE_LISTEN_ONLY && hwTwaiInstalled);

  // 10) 回退期间 TWAI 处于瞬态 TWAI_STATE_RECOVERING：有界等待 STOPPED 后成功完成卸载
  resetFdModeSim();
  saveFalseSuccess = false;
  injectRecoveringOnTaskStart = true;
  assert(!canUsbRequestMode(false));
  assert(!hwTwaiInstalled && canTwaiUninstalledConfirmed);

  // 11) 外部已显式请求 setCanTxAdministrativeHold(true) 时，模式失败再自愈再切入 normal_can20 绝不误清外部停发锁！
  resetFdModeSim();
  setCanTxAdministrativeHold(true);
  assert(canTxAdministrativeRequested && !canFdModeHoldLatched);
  saveFalseSuccess = false;
  assert(!canUsbRequestMode(false));
  saveFalseSuccess = true;
  assert(canUsbRequestMode(true));
  assert(canUsbRequestMode(false));
  assert(canTxAdministrativeRequested && canTxAdministrativeHold);
  setCanTxAdministrativeHold(false);
  assert(!canTxAdministrativeHold);

  // 12) canMaintenanceActive()==true 时进入 canUsbModeService 绝不写 NVS Flash (不违反 OTA 驻留边界)
  resetFdModeSim();
  canMaintenanceRequested = true;
  canUsbModePending = true;
  saveCalls = 0;
  canUsbModeService();
  assert(saveCalls == 0 && canTxAdministrativeHold);

  return 0;
}
'''
        )
        compile_and_run_cpp(code, ["-DT2CAN_CAN_A_FD=1"])

    def test_fd_usb_logger_serial_blocks_active_in_listen_only_host(self):
        task_header = (ROOT / "can_usb_logger_task.h").read_text(encoding="utf-8").replace("#pragma once", "")
        code = (
            r'''
#include <algorithm>
#include <cassert>
#include <cstdint>
#include <cstring>
#include <deque>
#include <string>
#include <vector>

#define T2CAN_CAN_A_FD 1
#include "can_usb_logger_pure.h"
#define FW_VERSION "v3.30.3-FD"
#define pdMS_TO_TICKS(x) (x)
#define portENTER_CRITICAL(x) ((void)(x))
#define portEXIT_CRITICAL(x) ((void)(x))
constexpr int ESP_OK = 0;

int canUsbMux = 0;
bool canUsbCapturing = false, canSubsystemBusy = false;
bool mockPassiveMode = true;
uint32_t canUsbControllerEpoch = 1, canUsbMcpOverflowTotal = 0, now = 0;
CanUsbQueue<512> canUsbQueue;
struct twai_status_info_t { uint32_t rx_missed_count = 0, rx_overrun_count = 0; };
int twai_get_status_info(twai_status_info_t *) { return ESP_OK; }
uint32_t millis() { return now; }
bool canUsbPassive() { return mockPassiveMode; }

int modeRequestCalls = 0;
bool lastRequestedPassive = true;
bool canUsbRequestMode(bool passive) {
  ++modeRequestCalls;
  lastRequestedPassive = passive;
  mockPassiveMode = passive;
  return true;
}

struct StopLoop {};
int delayTicks = 0;
std::vector<std::string> emittedLines;

struct FakeSerial {
  bool connected = true;
  std::deque<char> rx;
  std::string curLine;
  operator bool() const { return connected; }
  void feed(const std::string &s) { for (char c : s) rx.push_back(c); }
  int available() const { return (int)rx.size(); }
  int read() { int c = rx.front(); rx.pop_front(); return c; }
  int availableForWrite() const { return 64; }
  void flush() { rx.clear(); }
  size_t write(const uint8_t *buf, size_t n) {
    for (size_t i = 0; i < n; ++i) {
      char c = (char)buf[i];
      curLine += c;
      if (c == '\n') {
        emittedLines.push_back(curLine);
        curLine.clear();
      }
    }
    return n;
  }
} Serial;

void vTaskDelay(int ticks) {
  now += (uint32_t)ticks;
  if (++delayTicks >= 25) throw StopLoop{};
}
'''
            + task_header
            + r'''
bool hasLine(const std::string &target) {
  return std::find(emittedLines.begin(), emittedLines.end(), target) != emittedLines.end();
}

int main() {
  // 1) FD 默认只听态 (canUsbPassive()==true) 下，串口发送 LOGGER START ACTIVE 必须被硬拦截且不触发 canUsbRequestMode(false)
  mockPassiveMode = true;
  modeRequestCalls = 0;
  delayTicks = 0;
  emittedLines.clear();
  Serial.feed("LOGGER START ACTIVE\n");
  try { canUsbTask(nullptr); } catch (const StopLoop &) {}
  assert(hasLine("@ERROR,active_mode_disabled_in_listen_only\n"));
  assert(modeRequestCalls == 0 && !canUsbCapturing);

  // 2) 只听态下 LOGGER START PASSIVE 正常放行
  delayTicks = 0;
  emittedLines.clear();
  Serial.feed("LOGGER START PASSIVE\nLOGGER STOP\n");
  try { canUsbTask(nullptr); } catch (const StopLoop &) {}
  assert(hasLine("@START,1,PASSIVE\n"));
  assert(modeRequestCalls == 1 && lastRequestedPassive);

  // 3) 用户已通过 /api/fd_bus_mode?mode=normal_can20&confirm=1 授权退出只听态 (canUsbPassive()==false) 后，
  //    LOGGER START ACTIVE 允许正常启动抓包
  mockPassiveMode = false;
  modeRequestCalls = 0;
  delayTicks = 0;
  emittedLines.clear();
  Serial.feed("LOGGER START ACTIVE\nLOGGER STOP\n");
  try { canUsbTask(nullptr); } catch (const StopLoop &) {}
  assert(hasLine("@START,2,ACTIVE\n"));
  assert(modeRequestCalls == 1 && !lastRequestedPassive);

  return 0;
}
'''
        )
        compile_and_run_cpp(
            code, ["-DT2CAN_CAN_A_FD=1", "-fexceptions", "-Wno-unused-parameter"]
        )

    def test_http_fd_bus_mode_safe_fallback_and_reset_listen_only_host(self):
        core_text = (ROOT / "can_core.h").read_text(encoding="utf-8")
        api_text = (ROOT / "web_api.h").read_text(encoding="utf-8")
        extracted = (
            extract_c_function(core_text, "canMaintenanceActive")
            + extract_c_function(core_text, "setCanTxAdministrativeHold")
            + extract_c_function(api_text, "resetNvsKeepBleFinalize")
            + extract_c_function(api_text, "httpResetFirmwareSettings")
            + extract_c_function(api_text, "fdDiagSnapshotToJson")
            + extract_c_function(api_text, "fdEnforceSafeFallbackAfterModeFailure")
            + extract_c_function(api_text, "httpFdBusMode")
        )
        code = (
            r'''
#include <algorithm>
#include <cassert>
#include <cctype>
#include <cstdint>
#include <cstring>
#include <map>
#include <string>

#define T2CAN_CAN_A_FD 1
#include "mcp2518fd_can_a_pure.h"

struct ArdString : public std::string {
  using std::string::string;
  ArdString(const std::string &s) : std::string(s) {}
  void trim() {
    while (!empty() && std::isspace((unsigned char)front())) erase(begin());
    while (!empty() && std::isspace((unsigned char)back())) pop_back();
  }
  void toLowerCase() {
    for (char &c : *this) c = (char)std::tolower((unsigned char)c);
  }
};
using String = ArdString;
'''
            + JSON_WRITER
            + r'''
using esp_err_t = int;
using portMUX_TYPE = int;
using TaskHandle_t = void *;
constexpr int ESP_OK = 0, pdTRUE = 1, portMAX_DELAY = 10000;
#define pdMS_TO_TICKS(x) (x)
void portENTER_CRITICAL(portMUX_TYPE *) {}
void portEXIT_CRITICAL(portMUX_TYPE *) {}
void delay(int) {}

enum Mcp2518fdBootParkReason : uint8_t { MCP2518FD_PARK_NONE = 0u };
const char *mcp2518fdBootParkReasonName(uint8_t) { return "none"; }
const char *mcp2518fdInitFailStageName(uint8_t) { return "ok"; }
const char *mcp2518fdOpmodName(uint8_t m) { return m == 4 ? "config" : "listen_only"; }

struct Mcp2518fdDiagSnapshot {
  bool initialized = true, calibrated = true, quiesceConfirmed = false;
  bool inPlaceSafePark = false, allBusesQuiescedOnPark = false;
  uint8_t lastKnownOpmod = MCP2518FD_MODE_LISTEN_ONLY, targetOpmod = MCP2518FD_MODE_LISTEN_ONLY;
  uint8_t lastInitFailStage = 0, bootParkReason = 0;
  uint32_t measuredSysclkHz = 40000000u, nominalSysclkHz = 40000000u, cachedCiNbtcfg = 0x011E0707u;
  uint32_t lastCiCon = 0, lastOsc = 0, lastIocon = 0, lastCiTrec = 0, lastDevId = 0;
  uint32_t spiCrcErrorCount = 0, eccSecCount = 0, eccDedCount = 0;
  uint16_t lastEccErrAddr = 0;
  uint32_t fdfRejectedCount = 0, dlcRejectedCount = 0, fifoUaFaultCount = 0;
  uint32_t txBlockedPassiveOrModeCount = 0, quiesceFailCount = 0, lastFaultUptimeMs = 0;
};

struct MockFdCanA {
  Mcp2518fdDiagSnapshot snap;
  int crossCoreQuiesceCalls = 0;
  Mcp2518fdDiagSnapshot snapshotDiagnostics() const { return snap; }
  bool quiesce(bool) {
    ++crossCoreQuiesceCalls;
    return true;
  }
} Can_A;

bool canUsbPassiveMode = true;
bool canUsbTransitionHeld = false;
bool canFdModeHoldLatched = false;
bool canMaintenanceRequested = false;
bool vehicleProfileSetupMode = false, vehicleProfileNvsError = false;
bool mcpReady = true, twaiReady = true;
bool canTwaiNeverInstalledOnBoot = false, canTwaiUninstalledConfirmed = false;
bool canTxAdministrativeRequested = false;
volatile bool canTxAdministrativeHold = true;
bool canMaintenanceObservedCanRuntime = true;
int canTxBarrierMutex = 1;
bool barrierLockOk = true;
int lastBarrierWaitTicks = 0;
TaskHandle_t canTaskTwaiHandle = nullptr;
bool canTaskTwaiQuiesced = true;
int crossCoreTwaiStops = 0;

bool canUsbPassive() { return __atomic_load_n(&canUsbPassiveMode, __ATOMIC_ACQUIRE); }
bool canUsbTxHeld() { return canUsbPassive() || __atomic_load_n(&canUsbTransitionHeld, __ATOMIC_ACQUIRE); }
int xSemaphoreTake(int, int ticks) {
  lastBarrierWaitTicks = ticks;
  return barrierLockOk ? pdTRUE : 0;
}
void xSemaphoreGive(int) {}
esp_err_t twai_stop() { ++crossCoreTwaiStops; return ESP_OK; }

bool mockModeTransitionOk = true;
bool mockSupervisorQuiescedOnFail = true;
bool mockTwaiUninstalledOnFail = true;
bool canUsbRequestMode(bool targetPassive) {
  if (!barrierLockOk) return false;
  if (!mockModeTransitionOk) {
    // 模拟唯一硬件所有者 canUsbModeService 回退结果（或 5000ms 超时未确认静默）
    __atomic_store_n(&canUsbPassiveMode, true, __ATOMIC_RELEASE);
    canUsbTransitionHeld = true;
    mcpReady = false;
    twaiReady = false;
    canTwaiUninstalledConfirmed = mockTwaiUninstalledOnFail;
    Can_A.snap.initialized = false;
    Can_A.snap.quiesceConfirmed = mockSupervisorQuiescedOnFail;
    Can_A.snap.lastKnownOpmod = mockSupervisorQuiescedOnFail ? MCP2518FD_MODE_CONFIG : MCP2518FD_MODE_NORMAL_CAN20;
    return false;
  }
  __atomic_store_n(&canUsbPassiveMode, targetPassive, __ATOMIC_RELEASE);
  canUsbTransitionHeld = false;
  mcpReady = true;
  twaiReady = true;
  canTwaiUninstalledConfirmed = false;
  Can_A.snap.initialized = true;
  Can_A.snap.quiesceConfirmed = false;
  Can_A.snap.lastKnownOpmod = targetPassive ? MCP2518FD_MODE_LISTEN_ONLY : MCP2518FD_MODE_NORMAL_CAN20;
  canTxAdministrativeHold = canTxAdministrativeRequested || canUsbTxHeld();
  return true;
}

bool persistedPassive = true, saveModeOk = true;
bool canUsbSaveMode(bool p) { if (!saveModeOk) return false; persistedPassive = p; return true; }
bool resetNvsKeepBleClearApplicationNamespaces() { return true; }
bool vehicleProfileWriteBootstrapMarker(bool) { return true; }
bool resetNvsKeepBleGuardWrite(bool) { return true; }
bool prepareCanForMaintenance() { return true; }
void invalidateCanTxStateForFullRecovery() {}
bool tlsscRestoreEnabled = true;
bool resetFirmwareSettingsPreserveProfileAndBle() { return true; }
struct FeatureConfigV37Pure { uint8_t r79Bit18Mode = 0, noaStabilizationSeconds = 3, cancelPauseSeconds = 5; };
FeatureConfigV37Pure featureConfigV37DefaultsPure() { return {}; }
bool featureConfigWriteSchema3Values(const FeatureConfigV37Pure &) { return true; }
bool featureConfigSchema3ReadBackMatches(const FeatureConfigV37Pure &) { return true; }
portMUX_TYPE r79LabMux = 0, blinkAMux = 0;
uint8_t r79Bit18Policy = 0, blinkANoaStabilizationSeconds = 0, blinkACancelPauseSeconds = 0;
struct DummyState {} r79FixedQuietState, autoBlinkerNoaSessionState, autoBlinkerCancelPauseState;
void autoBlinkerNoaSessionResetPure(DummyState &) {}
void autoBlinkerCancelPauseResetPure(DummyState &) {}
int reboots = 0;
void restartT2CanSafely() { ++reboots; }

struct Server {
  std::map<std::string, String> args;
  int code = 0;
  String body;
  bool hasArg(const char *k) const { return args.count(k) > 0; }
  String arg(const char *k) const { return args.count(k) ? args.at(k) : String(""); }
  void send(int c, const char *, const String &b) { code = c; body = b; }
} server;
'''
            + extracted
            + r'''
int main() {
  // 1) 未带 confirm=1 请求切入 normal_can20 必须返回 400 拒绝
  server.args = {{"mode", "normal_can20"}};
  httpFdBusMode();
  assert(server.code == 400 && canUsbPassive());

  // 2) 模式切换失败时：webTask 绝不跨核直接调用 Can_A.quiesce / twai_stop（零竞态）！
  //    a) Supervisor 已确认 Can_A 停入 Config(0x04) 且 TWAI 已确认卸载 -> 报告 quiesced_config + partial_init_quiesced
  mockModeTransitionOk = false;
  mockSupervisorQuiescedOnFail = true;
  mockTwaiUninstalledOnFail = true;
  Can_A.crossCoreQuiesceCalls = 0;
  crossCoreTwaiStops = 0;
  server.args = {{"mode", "normal_can20"}, {"confirm", "1"}};
  httpFdBusMode();
  assert(server.code == 503);
  assert(Can_A.crossCoreQuiesceCalls == 0 && crossCoreTwaiStops == 0);
  assert(canUsbPassive() && canTxAdministrativeHold && canUsbTransitionHeld);
  String diagJson = fdDiagSnapshotToJson();
  assert(diagJson.find("\"bootLifecycleState\":\"partial_init_quiesced\"") != String::npos);
  assert(diagJson.find("\"busMode\":\"quiesced_config\"") != String::npos);
  assert(diagJson.find("\"busMode\":\"listen_only\"") == String::npos);
  assert(diagJson.find("\"busMode\":\"normal_can20\"") == String::npos);

  //    b) 若 Can_A 已停入 Config(0x04) 但 TWAI 停机/卸载失败 (!canTwaiUninstalledConfirmed && !canTwaiNeverInstalledOnBoot)，
  //       严禁谎报 quiesced_config / partial_init_quiesced！必须诚实报告 stop_unconfirmed + safe_hold_unconfirmed！
  mockSupervisorQuiescedOnFail = true;
  mockTwaiUninstalledOnFail = false;
  httpFdBusMode();
  assert(server.code == 503);
  diagJson = fdDiagSnapshotToJson();
  assert(diagJson.find("\"bootLifecycleState\":\"stop_unconfirmed\"") != String::npos);
  assert(diagJson.find("\"busMode\":\"safe_hold_unconfirmed\"") != String::npos);
  assert(diagJson.find("\"busMode\":\"quiesced_config\"") == String::npos);
  assert(diagJson.find("\"busMode\":\"listen_only\"") == String::npos);

  //    c) SPI 断线或 5000ms 超时导致 Can_A 停机未确认 (!quiesceConfirmed) -> 严禁谎报 listen_only，必须报 safe_hold_unconfirmed！
  mockSupervisorQuiescedOnFail = false;
  mockTwaiUninstalledOnFail = true;
  httpFdBusMode();
  assert(server.code == 503);
  diagJson = fdDiagSnapshotToJson();
  assert(diagJson.find("\"bootLifecycleState\":\"stop_unconfirmed\"") != String::npos);
  assert(diagJson.find("\"busMode\":\"safe_hold_unconfirmed\"") != String::npos);
  assert(diagJson.find("\"busMode\":\"listen_only\"") == String::npos);

  //    d) 若 canTxBarrierMutex 被异常卡死 (barrierLockOk=false)：
  //       fdEnforceSafeFallbackAfterModeFailure -> setCanTxAdministrativeHold(true) 必须有界 500ms 超时返回 503，绝不 portMAX_DELAY 死锁！
  barrierLockOk = false;
  lastBarrierWaitTicks = 0;
  canTxAdministrativeHold = false;
  httpFdBusMode();
  assert(server.code == 503 && lastBarrierWaitTicks == 500);
  assert(canTxAdministrativeHold && canTxAdministrativeRequested && canUsbTransitionHeld);
  barrierLockOk = true;

  //    e) 随后调用 POST /api/fd_bus_mode?mode=listen_only 自愈恢复，再切入 normal_can20 正常工作
  mockModeTransitionOk = true;
  server.args = {{"mode", "listen_only"}};
  httpFdBusMode();
  assert(server.code == 200);
  assert(server.body.find("\"bootLifecycleState\":\"operational\"") != String::npos);
  assert(server.body.find("\"busMode\":\"listen_only\"") != String::npos);

  server.args = {{"mode", "normal_can20"}, {"confirm", "1"}};
  httpFdBusMode();
  assert(server.code == 200 && !canTxAdministrativeHold);
  assert(server.body.find("\"bootLifecycleState\":\"operational\"") != String::npos);
  assert(server.body.find("\"busMode\":\"normal_can20\"") != String::npos);

  // 3) 全面核验 /api/fd_diag 启动三态与故障诚实性（绝不因 passiveNow==true 谎报 listen_only）：
  //    a) 纯 Setup 从未触碰硬件 -> never_installed / setup_never_installed
  canMaintenanceObservedCanRuntime = false;
  vehicleProfileSetupMode = true;
  canUsbPassiveMode = true;
  canUsbTransitionHeld = false;
  mcpReady = twaiReady = false;
  Can_A.snap.inPlaceSafePark = false;
  Can_A.snap.initialized = false;
  Can_A.snap.quiesceConfirmed = false;
  diagJson = fdDiagSnapshotToJson();
  assert(diagJson.find("\"bootLifecycleState\":\"never_installed\"") != String::npos);
  assert(diagJson.find("\"busMode\":\"setup_never_installed\"") != String::npos);
  assert(diagJson.find("\"busMode\":\"listen_only\"") == String::npos);

  //    b) 就地安全驻留且全部外设已确认静默 -> partial_init_quiesced / safe_park_quiesced
  canMaintenanceObservedCanRuntime = true;
  Can_A.snap.inPlaceSafePark = true;
  Can_A.snap.allBusesQuiescedOnPark = true;
  diagJson = fdDiagSnapshotToJson();
  assert(diagJson.find("\"bootLifecycleState\":\"partial_init_quiesced\"") != String::npos);
  assert(diagJson.find("\"busMode\":\"safe_park_quiesced\"") != String::npos);
  assert(diagJson.find("\"busMode\":\"listen_only\"") == String::npos);

  //    c) 就地安全驻留但 SPI/TWAI 停机未确认 -> stop_unconfirmed / safe_park_unconfirmed
  Can_A.snap.allBusesQuiescedOnPark = false;
  diagJson = fdDiagSnapshotToJson();
  assert(diagJson.find("\"bootLifecycleState\":\"stop_unconfirmed\"") != String::npos);
  assert(diagJson.find("\"busMode\":\"safe_park_unconfirmed\"") != String::npos);
  assert(diagJson.find("\"busMode\":\"listen_only\"") == String::npos);

  //    d) 运行期软硬件模式失配（passiveNow==true 但硬件仍在 0x06） -> stop_unconfirmed / mode_mismatch_fault
  vehicleProfileSetupMode = false;
  Can_A.snap.inPlaceSafePark = false;
  Can_A.snap.initialized = true;
  Can_A.snap.quiesceConfirmed = false;
  Can_A.snap.lastKnownOpmod = MCP2518FD_MODE_NORMAL_CAN20;
  mcpReady = twaiReady = true;
  canUsbPassiveMode = true;
  canUsbTransitionHeld = false;
  diagJson = fdDiagSnapshotToJson();
  assert(diagJson.find("\"bootLifecycleState\":\"stop_unconfirmed\"") != String::npos);
  assert(diagJson.find("\"busMode\":\"mode_mismatch_fault\"") != String::npos);
  assert(diagJson.find("\"busMode\":\"listen_only\"") == String::npos);

  // 4) 重置 NVS (Keep BLE) 与重置全部固件设置时，必须将历史残留的 persistedPassive=false 恢复为 true (Listen-Only)
  persistedPassive = false;
  canUsbPassiveMode = false;
  assert(resetNvsKeepBleFinalize());
  assert(persistedPassive && canUsbPassive());

  persistedPassive = false;
  canUsbPassiveMode = false;
  reboots = 0;
  httpResetFirmwareSettings();
  assert(server.code == 200 && reboots == 1);
  assert(persistedPassive && canUsbPassive());

  return 0;
}
'''
        )
        compile_and_run_cpp(code, ["-DT2CAN_CAN_A_FD=1"])

    def test_fd_supervisor_manual_reinit_unlock_and_boot_hold_sync_host(self):
        ino_text = next(ROOT.glob("*.ino")).read_text(encoding="utf-8")
        self.assertIn(
            "canUsbLoadMode();\n  setCanTxAdministrativeHold(false);",
            ino_text.split("nvs_flash_init()", 1)[1],
        )

        usb_text = (ROOT / "can_usb_logger.h").read_text(encoding="utf-8")
        core_text = (ROOT / "can_core.h").read_text(encoding="utf-8")
        rt_text = (ROOT / "can_runtime.h").read_text(encoding="utf-8")
        api_text = (ROOT / "web_api.h").read_text(encoding="utf-8")
        extracted = (
            extract_c_function(usb_text, "canUsbPassive")
            + extract_c_function(usb_text, "canUsbTxHeld")
            + extract_c_function(core_text, "canMaintenanceActive")
            + extract_c_function(core_text, "setCanTxAdministrativeHold")
            + extract_c_function(rt_text, "recoveryFresh")
            + extract_c_function(rt_text, "recordCanTaskHeartbeatTimeout")
            + extract_c_function(rt_text, "requestCanSubsystemRestart")
            + extract_c_function(rt_text, "recoveryTwaiInstallFresh")
            + extract_c_function(rt_text, "recoveryTwaiFullReinit")
            + extract_c_function(rt_text, "recoveryStopCanTasksChecked")
            + extract_c_function(rt_text, "recoveryHardReinitialize")
            + extract_c_function(rt_text, "canRecoverySupervisorTick")
            + extract_c_function(rt_text, "canUsbModeService")
            + extract_c_function(rt_text, "canUsbRequestMode")
            + extract_c_function(rt_text, "canSupervisorTask")
            + extract_c_function(api_text, "httpCanHardReinit")
            + extract_c_function(api_text, "fdDiagSnapshotToJson")
            + extract_c_function(api_text, "fdEnforceSafeFallbackAfterModeFailure")
            + extract_c_function(api_text, "httpFdBusMode")
        )
        code = (
            r'''
#include <algorithm>
#include <cassert>
#include <cctype>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <map>
#include <string>

#define T2CAN_CAN_A_FD 1
#include "mcp2518fd_can_a_pure.h"

struct ArdString : public std::string {
  using std::string::string;
  ArdString(const std::string &s) : std::string(s) {}
  void trim() {
    while (!empty() && std::isspace((unsigned char)front())) erase(begin());
    while (!empty() && std::isspace((unsigned char)back())) pop_back();
  }
  void toLowerCase() {
    for (char &c : *this) c = (char)std::tolower((unsigned char)c);
  }
};
using String = ArdString;
'''
            + JSON_WRITER
            + r'''
using esp_err_t = int;
using gpio_num_t = int;
using portMUX_TYPE = int;
using TaskHandle_t = void *;
constexpr int ESP_OK = 0, ESP_FAIL = -1, ESP_ERR_INVALID_ARG = 0x102, ESP_ERR_INVALID_STATE = 0x103;
constexpr int pdTRUE = 1, portMAX_DELAY = 10000;
constexpr int CAN_TX = 7, CAN_RX = 6, INPUT = 0;
constexpr int TWAI_MODE_LISTEN_ONLY = 2, TWAI_MODE_NORMAL = 0;
constexpr int TWAI_STATE_RUNNING = 0, TWAI_STATE_STOPPED = 1, TWAI_STATE_BUS_OFF = 2, TWAI_STATE_RECOVERING = 3;
constexpr uint8_t CAN_SUP_NONE = 0, CAN_SUP_HARD_ACQUIRE = 1, CAN_SUP_HARD_STALE = 2, CAN_SUP_HARD_MANUAL = 3;
constexpr uint8_t CAN_REC_NONE = 0, CAN_REC_COLD_ACQUIRE_TIMEOUT = 1, CAN_REC_WAKE_ACQUIRE_TIMEOUT = 2;
constexpr uint8_t CAN_REC_ONE_BUS_STALE = 3, CAN_REC_TASK_HEARTBEAT_TIMEOUT = 4, CAN_REC_MANUAL = 5;
constexpr uint8_t CAN_TASK_HEARTBEAT_NONE = 0, CAN_TASK_HEARTBEAT_A = 1, CAN_TASK_HEARTBEAT_B = 2, CAN_TASK_HEARTBEAT_BOTH = 3;
constexpr uint32_t TWAI_TX_QUEUE_LEN = 16;
constexpr uint32_t TWAI_ALERT_TX_FAILED = 1, TWAI_ALERT_ERR_PASS = 2, TWAI_ALERT_BUS_ERROR = 4;
constexpr uint32_t TWAI_ALERT_BUS_OFF = 8, TWAI_ALERT_RX_DATA = 16, TWAI_ALERT_RX_QUEUE_FULL = 32;
constexpr uint32_t RECOVERY_TWAI_WAIT_MS = 1800, RECOVERY_TASK_STOP_SETTLE_MS = 50;
constexpr uint32_t RECOVERY_TASK_START_GRACE_MS = 5000, RECOVERY_TASK_HEARTBEAT_TIMEOUT_MS = 5000;
constexpr uint32_t RECOVERY_BUS_FRESH_MS = 1000, RECOVERY_SLEEP_QUIET_MS = 5000;
constexpr uint32_t RECOVERY_ONE_BUS_STALE_MS = 5000, RECOVERY_HARD_COOLDOWN_MS = 10000;
constexpr uint32_t RECOVERY_WAKE_ACQUIRE_MS = 5000, RECOVERY_COLD_FIRST_ACQUIRE_MS = 5000, RECOVERY_COLD_RETRY_INTERVAL_MS = 5000;
constexpr uint8_t RECOVERY_COLD_MAX_RETRIES = 3;
#define TWAI_GENERAL_CONFIG_DEFAULT(tx, rx, mode) {mode, 0, 0}
#define TWAI_TIMING_CONFIG_500KBITS() {500}
#define TWAI_FILTER_CONFIG_ACCEPT_ALL() {0}
#define pdMS_TO_TICKS(x) (x)
#define T2CAN_SERIAL_PRINTF(...) ((void)0)
#define T2CAN_SERIAL_PRINTLN(...) ((void)0)
void portENTER_CRITICAL(portMUX_TYPE *) {}
void portEXIT_CRITICAL(portMUX_TYPE *) {}

struct twai_general_config_t { int mode; int rx_queue_len; int tx_queue_len; };
struct twai_timing_config_t { int kbps; };
struct twai_filter_config_t { int f; };
struct twai_status_info_t { int state; };
const char *esp_err_to_name(esp_err_t) { return "ERR"; }
void canTwaiResetErrorAlertWindow() {}

enum Mcp2518fdBootParkReason : uint8_t {
  MCP2518FD_PARK_NONE = 0u,
  MCP2518FD_PARK_RECOVERY_UNQUIESCED = 4u,
};
const char *mcp2518fdBootParkReasonName(uint8_t) { return "none"; }
const char *mcp2518fdInitFailStageName(uint8_t) { return "ok"; }
const char *mcp2518fdOpmodName(uint8_t m) { return m == 4 ? "config" : "listen_only"; }
const char *canRecoveryDiagnosticReasonName(uint8_t) { return "manual"; }

struct Mcp2518fdDiagSnapshot {
  bool initialized = true, calibrated = true, quiesceConfirmed = false;
  bool inPlaceSafePark = false, allBusesQuiescedOnPark = false;
  uint8_t lastKnownOpmod = MCP2518FD_MODE_LISTEN_ONLY, targetOpmod = MCP2518FD_MODE_LISTEN_ONLY;
  uint8_t lastInitFailStage = 0, bootParkReason = 0;
  uint32_t measuredSysclkHz = 40000000u, nominalSysclkHz = 40000000u, cachedCiNbtcfg = 0x011E0707u;
  uint32_t lastCiCon = 0, lastOsc = 0, lastIocon = 0, lastCiTrec = 0, lastDevId = 0;
  uint32_t spiCrcErrorCount = 0, eccSecCount = 0, eccDedCount = 0;
  uint16_t lastEccErrAddr = 0;
  uint32_t fdfRejectedCount = 0, dlcRejectedCount = 0, fifoUaFaultCount = 0;
  uint32_t txBlockedPassiveOrModeCount = 0, quiesceFailCount = 0, lastFaultUptimeMs = 0;
};

struct MockFdCanA {
  Mcp2518fdDiagSnapshot snap;
  Mcp2518fdDiagSnapshot snapshotDiagnostics() const { return snap; }
  bool quiesce(bool) {
    snap.initialized = false;
    snap.quiesceConfirmed = true;
    snap.lastKnownOpmod = MCP2518FD_MODE_CONFIG;
    return true;
  }
  bool isSpiStarted() const { return true; }
  void recordInPlaceSafePark(Mcp2518fdBootParkReason r, bool q) {
    snap.inPlaceSafePark = true;
    snap.bootParkReason = (uint8_t)r;
    snap.allBusesQuiescedOnPark = q;
  }
} Can_A;

struct CanTaskTimeoutSnapshotPure { uint32_t heartbeatAgeMs = 0; };
int canTaskMcpDiagnostics = 0, canTaskTwaiDiagnostics = 0;
void canTaskDiagnosticsResetPure(int &) {}
uint8_t canTaskStateCode(TaskHandle_t) { return 0; }
uint32_t uxTaskGetStackHighWaterMark(TaskHandle_t) { return 4096; }
CanTaskTimeoutSnapshotPure canTaskDiagnosticsSnapshotPure(int &, uint32_t, uint8_t, uint32_t) { return {}; }
bool canTaskHeartbeatTimedOutPure(uint32_t, uint32_t, uint32_t) { return false; }

portMUX_TYPE canRecoveryMux = 0, stateMux = 0;
uint8_t canSupervisorCommand = CAN_SUP_NONE, canPendingHardDiagReason = CAN_REC_NONE;
uint8_t canLastHardReinitReason = 0, canLastHardDiagReason = 0;
uint32_t canHardReinitCount = 0, canHardReinitFailCount = 0;
uint8_t canTaskHeartbeatLastCause = 0;
uint32_t canTaskHeartbeatLastAgeAms = 0, canTaskHeartbeatLastAgeBms = 0;
CanTaskTimeoutSnapshotPure canTaskHeartbeatLastSnapshotA, canTaskHeartbeatLastSnapshotB;
uint32_t canTaskHeartbeatTimeoutCountA = 0, canTaskHeartbeatTimeoutCountB = 0, canTaskHeartbeatTimeoutCountBoth = 0;
uint32_t recoveryOneBusStaleStartMs = 0, recoveryWakeAcquireStartMs = 0, recoveryLastBothActiveMs = 0, recoveryLastHardRequestMs = 0;
uint32_t canRecoverySleepCount = 0, canRecoveryWakeCount = 0;
uint8_t recoveryColdRetryCount = 0;
bool recoveryEverBothActive = false, recoverySleeping = false, recoveryColdRetriesExhausted = false;
int apDisplayHold = 0;
void apDisplayBeginHardInitPure(int &, uint32_t) {}
int8_t bootCaptureHardStart(uint8_t) { return 0; }
void bootCaptureHardFinish(int8_t, bool) {}
void canBusOffPersistenceService(uint32_t) {}
void restartT2CanSafely() {}

bool canUsbPassiveMode = true, canUsbTransitionHeld = false, canUsbModePending = false;
bool canUsbModeResult = false, canUsbModeFinished = false;
bool canFdModeHoldLatched = false, canUsbModeInFlight = false, canUsbModeCancelled = false;
bool canTxAdministrativeRequested = false;
volatile bool canTxAdministrativeHold = true;
bool canMaintenanceRequested = false, canMaintenanceSupervisorParked = false;
bool canMaintenanceObservedCanRuntime = true;
bool canSubsystemBusy = false, canTasksStopping = false;
bool canTaskMcpQuiesced = false, canTaskTwaiQuiesced = false;
bool mcpReady = true, twaiReady = true, mcpSpiStarted = true;
bool vehicleProfileSetupMode = false, vehicleProfileNvsError = false;
bool canTwaiNeverInstalledOnBoot = false, canTwaiUninstalledConfirmed = false;
bool recoveryTasksLastQuiesced = true;
int canTxBarrierMutex = 1;
TaskHandle_t canSupervisorHandle = (TaskHandle_t)1;
TaskHandle_t canTaskMcpHandle = (TaskHandle_t)2;
TaskHandle_t canTaskTwaiHandle = (TaskHandle_t)3;
uint32_t canUsbControllerEpoch = 0, lastCanAFrameMs = 0, lastCanBFrameMs = 0, canInitTime = 0;
uint32_t canTaskMcpHeartbeatMs = 0, canTaskTwaiHeartbeatMs = 0;

uint32_t now = 0;
bool aSuccess = true, bSuccess = true, saveOk = true, persistedPassive = true;
bool hwTwaiInstalled = true;
int hwTwaiMode = TWAI_MODE_LISTEN_ONLY, hwTwaiState = TWAI_STATE_RUNNING;
bool driveServiceInsideDelay = false, inSupervisorLoop = false;
int supervisorLoopTicks = 0;
struct StopSupervisorLoop {};

uint32_t millis() { return now; }
void delay(int ms) { now += (uint32_t)ms; }
int xSemaphoreTake(int, int) { return pdTRUE; }
void xSemaphoreGive(int) {}
void vTaskDelete(TaskHandle_t) {}
void pinMode(int, int) {}
void invalidateCanTxStateForFullRecovery() {}
bool canUsbSaveMode(bool p) {
  if (!saveOk) return false;
  persistedPassive = p;
  return true;
}
bool recoveryMcpColdInit() {
  mcpReady = aSuccess;
  if (aSuccess) {
    Can_A.snap.initialized = true;
    Can_A.snap.quiesceConfirmed = false;
    Can_A.snap.lastKnownOpmod = canUsbPassiveMode ? MCP2518FD_MODE_LISTEN_ONLY : MCP2518FD_MODE_NORMAL_CAN20;
  }
  return aSuccess;
}
bool recoveryStartCanTasks() {
  canTaskMcpHandle = (TaskHandle_t)2;
  canTaskTwaiHandle = (TaskHandle_t)3;
  return true;
}
esp_err_t twai_get_status_info(twai_status_info_t *st) {
  if (!hwTwaiInstalled) return ESP_ERR_INVALID_ARG;
  st->state = hwTwaiState;
  return ESP_OK;
}
esp_err_t twai_driver_install(const twai_general_config_t *g, const twai_timing_config_t *, const twai_filter_config_t *) {
  if (hwTwaiInstalled) return ESP_ERR_INVALID_STATE;
  if (!bSuccess) return ESP_FAIL;
  hwTwaiInstalled = true;
  hwTwaiMode = g->mode;
  hwTwaiState = TWAI_STATE_STOPPED;
  return ESP_OK;
}
esp_err_t twai_start() {
  if (!hwTwaiInstalled || hwTwaiState != TWAI_STATE_STOPPED) return ESP_ERR_INVALID_STATE;
  hwTwaiState = TWAI_STATE_RUNNING;
  return ESP_OK;
}
esp_err_t twai_reconfigure_alerts(uint32_t, uint32_t *) { return ESP_OK; }
esp_err_t twai_initiate_recovery() { hwTwaiState = TWAI_STATE_STOPPED; return ESP_OK; }
esp_err_t twai_stop() {
  if (!hwTwaiInstalled) return ESP_ERR_INVALID_ARG;
  if (hwTwaiState != TWAI_STATE_RUNNING) return ESP_ERR_INVALID_STATE;
  hwTwaiState = TWAI_STATE_STOPPED;
  return ESP_OK;
}
esp_err_t twai_driver_uninstall() {
  if (!hwTwaiInstalled) return ESP_ERR_INVALID_ARG;
  if (hwTwaiState != TWAI_STATE_STOPPED && hwTwaiState != TWAI_STATE_BUS_OFF) return ESP_ERR_INVALID_STATE;
  hwTwaiInstalled = false;
  return ESP_OK;
}

static void canUsbModeService();
void vTaskDelay(int ticks) {
  now += (uint32_t)ticks;
  if (canTaskMcpHandle) canTaskMcpQuiesced = true;
  if (canTaskTwaiHandle) canTaskTwaiQuiesced = true;
  if (driveServiceInsideDelay && canUsbModePending) {
    driveServiceInsideDelay = false;
    canUsbModeService();
    driveServiceInsideDelay = true;
    return;
  }
  if (inSupervisorLoop && !canSubsystemBusy && (ticks == 20 || ticks == 100)) {
    throw StopSupervisorLoop{};
  }
}

struct Server {
  std::map<std::string, String> args;
  int code = 0;
  String body;
  bool hasArg(const char *k) const { return args.count(k) > 0; }
  String arg(const char *k) const { return args.count(k) ? args.at(k) : String(""); }
  void send(int c, const char *, const String &b) { code = c; body = b; }
} server;
'''
            + extracted
            + r'''
void runSupervisorOnce() {
  inSupervisorLoop = true;
  supervisorLoopTicks = 0;
  try { canSupervisorTask(nullptr); } catch (const StopSupervisorLoop &) {}
  inSupervisorLoop = false;
}

int main() {
  // 1) 冷启动 canUsbModeFinished==false 时，若 httpFdBusMode 因前置检查失败 (!mcpReady) 触发
  //    fdEnforceSafeFallbackAfterModeFailure() 锁存 canUsbTransitionHeld=true + canFdModeHoldLatched=true，
  //    用户调用 POST /api/system/reinit-can 必须被真实 canSupervisorTask 放行执行（绝不因 !canUsbModeFinished 死锁），
  //    恢复双路 Listen-Only 并持久化 usblog.passive=true，且后续切入 normal_can20 正常解锁发送屏障！
  canUsbModeFinished = false;
  mcpReady = false;
  twaiReady = false;
  hwTwaiInstalled = false;
  canTwaiUninstalledConfirmed = true;
  persistedPassive = false;
  server.args = {{"mode", "normal_can20"}, {"confirm", "1"}};
  httpFdBusMode();
  assert(server.code == 503 && !canUsbModeFinished && canUsbTransitionHeld && canFdModeHoldLatched);

  httpCanHardReinit();
  assert(server.code == 202 && canSupervisorCommand == CAN_SUP_HARD_MANUAL);
  runSupervisorOnce();
  assert(!canUsbTransitionHeld && !canFdModeHoldLatched && !canTxAdministrativeRequested);
  assert(canTxAdministrativeHold && canUsbPassive() && persistedPassive);
  assert(mcpReady && twaiReady && hwTwaiInstalled && hwTwaiMode == TWAI_MODE_LISTEN_ONLY);
  assert(fdDiagSnapshotToJson().find("\"busMode\":\"listen_only\"") != String::npos);

  // 随后通过 HTTP 授权切入 normal_can20 必须将 canTxAdministrativeHold 彻底清零（无残留锁存）
  driveServiceInsideDelay = true;
  server.args = {{"mode", "normal_can20"}, {"confirm", "1"}};
  httpFdBusMode();
  driveServiceInsideDelay = false;
  assert(server.code == 200 && !canTxAdministrativeHold && !canUsbPassive());
  assert(server.body.find("\"busMode\":\"normal_can20\"") != String::npos);

  // 2) 若在挂起态执行 /api/system/reinit-can 时 Can_A 成功而 TWAI 失败 (aSuccess=true, bSuccess=false)，
  //    canSupervisorTask 必须兜底将刚启动的 Can_A 停回 Config(0x04) 静默态，严禁遗留半初始化控制器！
  canUsbTransitionHeld = true;
  aSuccess = true;
  bSuccess = false;
  httpCanHardReinit();
  runSupervisorOnce();
  assert(canUsbTransitionHeld && canTxAdministrativeHold);
  assert(!mcpReady && !twaiReady && Can_A.snap.quiesceConfirmed && Can_A.snap.lastKnownOpmod == MCP2518FD_MODE_CONFIG);

  return 0;
}
'''
        )
        compile_and_run_cpp(
            code, ["-DT2CAN_CAN_A_FD=1", "-fexceptions", "-Wno-unused-parameter"]
        )


if __name__ == "__main__":
    unittest.main()
