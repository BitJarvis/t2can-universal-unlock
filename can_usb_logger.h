#pragma once
#ifndef T2CAN_CAN_A_FD
#define T2CAN_CAN_A_FD 0
#endif
#include "can_usb_logger_pure.h"
#include <esp_timer.h>

// Producers do no USB IO or allocation. All queue access is serialized below.
static CanUsbQueue<512> canUsbQueue;
static portMUX_TYPE canUsbMux = portMUX_INITIALIZER_UNLOCKED;
static bool canUsbCapturing = false;
#if T2CAN_CAN_A_FD
// T-2CAN FD 上电初始态锁定为硬件只听模式，直至读取到 NVS 中用户显式授权的 passive=false
static bool canUsbPassiveMode = true;
#else
static bool canUsbPassiveMode = false;
#endif
static bool canUsbTransitionHeld = false;
static bool canUsbModePending = false;
static bool canUsbModeResult = false;
static bool canUsbModeFinished = false;
static uint32_t canUsbControllerEpoch = 0;
static uint32_t canUsbMcpOverflowTotal = 0;
static TaskHandle_t canUsbTaskHandle = nullptr;

static bool canUsbPassive() {
  return __atomic_load_n(&canUsbPassiveMode, __ATOMIC_ACQUIRE);
}
static bool canUsbTxHeld() {
  return canUsbPassive() || __atomic_load_n(&canUsbTransitionHeld, __ATOMIC_ACQUIRE);
}
#ifndef T2CAN_CAN_USB_SAVE_MODE_DEFINED
#define T2CAN_CAN_USB_SAVE_MODE_DEFINED 1
static bool canUsbSaveMode(bool passive) {
  Preferences prefs;
  if (!prefs.begin("usblog", false)) return false;
  const bool ok = prefs.putBool("passive", passive) == 1 &&
                  prefs.getBool("passive", !passive) == passive;
  prefs.end();
  return ok;
}
#endif
static void canUsbLoadMode() {
  Preferences prefs;
  // Failed configuration access chooses hardware listen-only until repaired.
  bool passive = true;
  if (prefs.begin("usblog", false)) {
#if T2CAN_CAN_A_FD
    // 闭环审查问题 #3：NVS 命名空间或 passive 键缺失时，FD 板默认保持双路硬件 Listen-Only (true)
    passive = prefs.isKey("passive") ? prefs.getBool("passive", true) : true;
#else
    passive = prefs.isKey("passive") ? prefs.getBool("passive", true) : false;
#endif
    prefs.end();
  }
  __atomic_store_n(&canUsbPassiveMode, passive, __ATOMIC_RELEASE);
}

static void canUsbObserve(uint8_t bus, uint32_t id, uint8_t flags,
                          uint8_t dlc, const uint8_t *data) {
  if (!__atomic_load_n(&canUsbCapturing, __ATOMIC_ACQUIRE)) return;
  if (bus > 1 || flags > 3 || dlc > 8 ||
      id > ((flags & 1) ? 0x1FFFFFFFUL : 0x7FFUL)) return;
  CanUsbFrame frame = {};
  frame.bus = bus; frame.id = id; frame.flags = flags; frame.dlc = dlc;
  if (!(flags & 2) && data) memcpy(frame.data, data, dlc);
  portENTER_CRITICAL(&canUsbMux);
  // Timestamp and sequence share ordering across both receive tasks.
  frame.timestampUs = (uint64_t)esp_timer_get_time();
  canUsbQueue.observe(frame);
  portEXIT_CRITICAL(&canUsbMux);
}

static bool canUsbRequestMode(bool passive);
static void canUsbTask(void *);

static void canUsbStartTask() {
  if (!canUsbTaskHandle)
    xTaskCreatePinnedToCore(canUsbTask, "usbCAN", 4096, nullptr, 1,
                            &canUsbTaskHandle, 0);
}
