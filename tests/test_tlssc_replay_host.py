"""TLSSC 0x331 免重启车机主动补发模块 —— 纯算法与宿主行为回归测试."""

import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
CXX = os.environ.get("CXX", "c++")


class TlsscReplayHostTests(unittest.TestCase):
    """覆盖 0x331 补丁校验、后台异步落盘、休眠唤醒重开窗与持锁安全门禁."""

    def test_tlssc_replay_pure_and_runtime_safety_host(self):
        core_state_text = (ROOT / "t2can_core_state.h").read_text(encoding="utf-8")
        core_state_pure = core_state_text[
            : core_state_text.index("// END HOST-TESTABLE LOGIC")
        ].replace("#pragma once", "")
        code = (
            r'''
#include <cassert>
#include <cstdint>
#include <cstring>
#include <map>
#include <string>
#include <vector>

struct ArdString : public std::string {
  using std::string::string;
  ArdString(const std::string &s) : std::string(s) {}
  ArdString &operator+=(unsigned long v) { append(std::to_string(v)); return *this; }
  ArdString &operator+=(long v) { append(std::to_string(v)); return *this; }
  using std::string::operator+=;
};
using String = ArdString;
#include "json_writer_arduino.h"

using esp_err_t = int;
using portMUX_TYPE = int;
constexpr int ESP_OK = 0, ESP_ERR_TIMEOUT = 0x107, ESP_ERR_INVALID_STATE = 0x103;
constexpr int pdTRUE = 1;
constexpr portMUX_TYPE portMUX_INITIALIZER_UNLOCKED = 0;
constexpr uint8_t CAN_TX_TRACE_SOURCE_DEFAULT = 0u;
void portENTER_CRITICAL(portMUX_TYPE *) {}
void portEXIT_CRITICAL(portMUX_TYPE *) {}
'''
            + core_state_pure
            + r'''
struct twai_message_t {
  uint32_t identifier = 0;
  uint8_t extd = 0;
  uint8_t rtr = 0;
  uint8_t data_length_code = 0;
  uint8_t flags = 0;
  uint8_t data[8] = {};
};

std::map<std::string, std::map<std::string, std::string>> nvsDisk;
int nvsWriteCalls = 0;
bool failNvsWrite = false;

struct Preferences {
  std::string ns;
  bool ro = true;
  bool begin(const char *name, bool readOnly) {
    ns = name;
    ro = readOnly;
    if (readOnly && !nvsDisk.count(ns)) return false;
    if (!readOnly) nvsDisk[ns];
    return true;
  }
  bool isKey(const char *k) const {
    auto it = nvsDisk.find(ns);
    return it != nvsDisk.end() && it->second.count(k) > 0;
  }
  String getString(const char *k, const char *defVal) const {
    auto it = nvsDisk.find(ns);
    if (it == nvsDisk.end() || !it->second.count(k)) return String(defVal);
    return it->second.at(k);
  }
  size_t putString(const char *k, const char *val) {
    ++nvsWriteCalls;
    if (ro || failNvsWrite) return 0;
    nvsDisk[ns][k] = val;
    return std::strlen(val);
  }
  void end() {}
};

uint32_t gNowMs = 100u;
uint32_t millis() { return gNowMs; }

bool bannedCar = true;
bool tlsscRestoreEnabled = true;
bool mockUsesYlTopology = false;
bool mockBannedSupported = true;
bool mockRestoreSupported = true;
bool mockCanBIsChassis = true;
bool twaiReady = true;
volatile bool canTxAdministrativeHold = false;
bool mockUsbPassive = false;
bool mockUsbTransitionHeld = false;
bool mockMaintenanceActive = false;
bool vehicleProfileSetupMode = false;
bool vehicleProfileNvsError = false;
bool mockSummonAdmissionOpen = true;
int canTxBarrierMutex = 1;
CanTxBarrierState canTxBarrierState = {1u, CAN_TX_FRESH_VH};

bool activeProfileUsesYlTopology() { return mockUsesYlTopology; }
bool activeProfileBannedCarSupported() { return mockBannedSupported; }
bool activeProfileTlsscRestoreSupported() { return mockRestoreSupported; }
bool activeCanBIsChassis() { return mockCanBIsChassis; }
bool canUsbPassive() { return mockUsbPassive; }
bool canUsbTxHeld() { return mockUsbPassive || mockUsbTransitionHeld; }
bool canMaintenanceActive() { return mockMaintenanceActive; }
bool twaiNonSummonAdmissionOpen() { return mockSummonAdmissionOpen; }
uint32_t canTxEpochSnapshot() { return canTxBarrierState.epoch; }
esp_err_t canTxTwaiTransmit(const twai_message_t *, uint32_t) { return ESP_OK; }

bool flipAdminHoldOnMutexTake = false;
int xSemaphoreTake(int, int) {
  if (flipAdminHoldOnMutexTake) {
    canTxAdministrativeHold = true;
  }
  return pdTRUE;
}
void xSemaphoreGive(int) {}

std::vector<twai_message_t> transmittedFrames;
int traceRecordCalls = 0;
esp_err_t mockTwaiTxResult = ESP_OK;
esp_err_t twai_transmit(const twai_message_t *msg, int) {
  if (mockTwaiTxResult == ESP_OK) {
    transmittedFrames.push_back(*msg);
  }
  return mockTwaiTxResult;
}
void canBTraceRecordTx(const twai_message_t *, esp_err_t, uint8_t) {
  ++traceRecordCalls;
}

#include "tlssc_replay.h"

void resetEnv() {
  nvsDisk.clear();
  nvsWriteCalls = 0;
  failNvsWrite = false;
  gNowMs = 100u;
  bannedCar = true;
  tlsscRestoreEnabled = true;
  mockUsesYlTopology = false;
  mockBannedSupported = true;
  mockRestoreSupported = true;
  mockCanBIsChassis = true;
  twaiReady = true;
  canTxAdministrativeHold = false;
  mockUsbPassive = false;
  mockUsbTransitionHeld = false;
  mockMaintenanceActive = false;
  vehicleProfileSetupMode = false;
  vehicleProfileNvsError = false;
  mockSummonAdmissionOpen = true;
  canTxBarrierState = {1u, CAN_TX_FRESH_VH}; // 注意：CAN A (PARTY) 未就绪，仅 VH fresh！
  flipAdminHoldOnMutexTake = false;
  transmittedFrames.clear();
  traceRecordCalls = 0;
  mockTwaiTxResult = ESP_OK;
  tlsNrLoad();
}

int main() {
  // 1) 空 NVS 首次上电：严禁凭空捏造合成帧发送
  resetEnv();
  tlsNrTick();
  assert(transmittedFrames.empty());
  assert(tlsNrState.replaySkip == 1u);

  // 2) 观察到车端 0x331：保留 byte0 高 2 位 (0x80) 并将低 6 位补丁为 0x1B -> 0x9B；
  //    GET 状态接口绝不触发 Flash 写入；后台 tlsNrPersistenceService 自动落盘至 "features/331replay"
  twai_message_t stock = {};
  stock.identifier = 0x331u;
  stock.data_length_code = 8u;
  const uint8_t rawStock[8] = {0x82u, 0x11u, 0x22u, 0x33u, 0x44u, 0x55u, 0x66u, 0x77u};
  std::memcpy(stock.data, rawStock, 8u);
  tlsNrObserve331(stock);
  assert(tlsNrState.frameValid && tlsNrState.dirty);
  assert(tlsNrState.frame[0] == 0x9Bu && tlsNrState.frame[7] == 0x77u);

  const int writesBeforeGet = nvsWriteCalls;
  String statusBeforeSave = tlsNrStatusJson();
  assert(nvsWriteCalls == writesBeforeGet); // GET 零 Flash 副作用！
  assert(statusBeforeSave.find("\"persisted\":false") != String::npos);

  gNowMs = 1500u;
  tlsNrPersistenceService(gNowMs);
  assert(nvsWriteCalls == 1);
  assert(nvsDisk["features"]["331replay"] == "9B11223344556677");
  assert(!tlsNrState.dirty && tlsNrState.savesThisBoot == 1u);

  // 3) 模拟次轮冷启动（仅 CAN B / VH fresh，CAN A 未唤醒）：立即以 10Hz 补发缓存的 0x331，
  //    一旦车端开始自己发 0x331 (<2000ms) 立即让位停手！
  gNowMs = 50u;
  transmittedFrames.clear();
  traceRecordCalls = 0;
  tlsNrLoad();
  assert(tlsNrState.frameValid && tlsNrState.savedValid && !tlsNrState.dirty);

  tlsNrTick();
  assert(transmittedFrames.size() == 1u && traceRecordCalls == 1);
  assert(transmittedFrames[0].identifier == 0x331u);
  assert(transmittedFrames[0].data[0] == 0x9Bu && transmittedFrames[0].data[1] == 0x11u);

  // 50ms 后节流不重复发；100ms 后发第 2 帧
  gNowMs = 100u;
  tlsNrTick();
  assert(transmittedFrames.size() == 1u);
  gNowMs = 150u;
  tlsNrTick();
  assert(transmittedFrames.size() == 2u);

  // 车端 0x331 到达后 2000ms 内立即让位 (yielded++)
  gNowMs = 200u;
  tlsNrObserve331(stock);
  gNowMs = 350u;
  tlsNrTick();
  assert(transmittedFrames.size() == 2u && tlsNrState.yielded == 1u);

  // 4) 关键缺陷修复验证：超过 60s 窗口过期并休眠 20s 后，CAN B 首帧非 0x331 唤醒即刻重开窗补发！
  gNowMs = 70000u;
  tlsNrTick(); // 窗口已过期 (>60s)
  assert(transmittedFrames.size() == 2u);

  const uint32_t prevCanBMs = 70000u;
  gNowMs = 90000u; // 休眠 20,000ms (>= 15,000ms) 后底盘总线首帧唤醒，此时 DAS 尚未发 0x331！
  tlsNrObserveCanBWakeGap(prevCanBMs, gNowMs);
  assert(tlsNrState.wakeRearms == 1u);
  tlsNrTick();
  assert(transmittedFrames.size() == 3u); // 在收到新 0x331 前已成功向车机铺底发送 0x9B！

  // 5) 安全门禁核验：
  //    a) T-2CAN FD 只听模式 (mockUsbPassive=true) 绝不发帧；
  gNowMs = 90200u;
  mockUsbPassive = true;
  tlsNrTick();
  assert(transmittedFrames.size() == 3u);
  mockUsbPassive = false;

  //    b) 持锁瞬间并发撞上 canTxAdministrativeHold=true：必须在 canTxBarrierMutex 锁内拦截！
  gNowMs = 90400u;
  flipAdminHoldOnMutexTake = true;
  tlsNrTick();
  assert(transmittedFrames.size() == 3u && tlsNrState.gateReject == 1u);
  flipAdminHoldOnMutexTake = false;
  canTxAdministrativeHold = false;

  //    c) Summon 负载削减期间 (twaiNonSummonAdmissionOpen()==false) 主动让出队列；
  gNowMs = 90600u;
  mockSummonAdmissionOpen = false;
  tlsNrTick();
  assert(transmittedFrames.size() == 3u && tlsNrState.replayBusy >= 1u);
  mockSummonAdmissionOpen = true;

  //    d) Model Y L / 2017 Model S 拓扑硬拦截不动作；
  mockUsesYlTopology = true;
  gNowMs = 90800u;
  tlsNrTick();
  assert(transmittedFrames.size() == 3u);
  mockUsesYlTopology = false;

  // 6) 兼容旧 baicyber/t2can-no-reboot 遗留的 "t2can/331replay" 只读自动迁移至 "features/331replay"
  nvsDisk.clear();
  nvsDisk["t2can"]["331replay"] = "5BABCDEF01234567";
  tlsNrLoad();
  assert(tlsNrState.frameValid && tlsNrState.dirty && tlsNrState.frame[0] == 0x5Bu);
  gNowMs = 95000u;
  tlsNrPersistenceService(gNowMs);
  assert(nvsDisk["features"]["331replay"] == "5BABCDEF01234567");

  // 7) NVS 中未打 0x1B 补丁的脏数据必须拒绝加载
  nvsDisk.clear();
  nvsDisk["features"]["331replay"] = "8211223344556677"; // 低 6 位为 0x02 != 0x1B
  tlsNrLoad();
  assert(!tlsNrState.frameValid);

  return 0;
}
'''
        )
        with tempfile.TemporaryDirectory(prefix="t2can-tlssc-replay-") as tmpdir:
            src = Path(tmpdir) / "test_tlssc_replay.cpp"
            exe = Path(tmpdir) / "test_tlssc_replay"
            src.write_text(code, encoding="utf-8")
            subprocess.run(
                [
                    CXX,
                    "-std=c++17",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    "-Werror=parentheses",
                    "-Wno-unused-function",
                    f"-I{ROOT}",
                    str(src),
                    "-o",
                    str(exe),
                ],
                check=True,
            )
            subprocess.run([str(exe)], check=True, timeout=10)


if __name__ == "__main__":
    unittest.main()
