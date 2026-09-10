#ifndef GAMEPAD_H
#define GAMEPAD_H

#include <Arduino.h>
#include <NimBLEDevice.h>
#include <cstring>

// ==================== BLE HID 常量 ====================
static const NimBLEUUID uuidServiceHid("1812");
static const NimBLEUUID uuidCharaReport("2a4d");
static const NimBLEUUID uuidCharaReportMap("2a4b");
static const NimBLEUUID uuidCharaHidInfo("2a4a");
static const NimBLEUUID uuidCharaHidCtrl("2a4c");
static const uint16_t APPEARANCE_GAMEPAD = 963;

// ==================== Q36 游戏手柄按键映射 ====================
enum Q36Hat : uint8_t {
  HAT_UP    = 0x00,
  HAT_UP_RT = 0x01,
  HAT_RIGHT = 0x02,
  HAT_DN_RT = 0x03,
  HAT_DOWN  = 0x04,
  HAT_DN_LT = 0x05,
  HAT_LEFT  = 0x06,
  HAT_UP_LT = 0x07,
  HAT_NONE  = 0xFF,
};

enum Q36Button : uint32_t {
  BTN_A      = 0x000001,
  BTN_B      = 0x000002,
  BTN_X      = 0x000008,
  BTN_Y      = 0x000010,
  BTN_L1     = 0x000040,
  BTN_R1     = 0x000080,
  BTN_L2     = 0x000100,
  BTN_R2     = 0xFF0200,
  BTN_R2_B   = 0x000200,
  BTN_SELECT = 0x000800,
  BTN_START  = 0x00000400,
};

// 位掩码按键 (支持组合键)
#define BM_A  0x000001
#define BM_B  0x000002
#define BM_X  0x000008
#define BM_Y  0x000010
#define BM_L1 0x000040
#define BM_R1 0x000080
#define BM_L2 0x000100

// ==================== 全局状态变量 ====================
static uint32_t g_btnCode = 0;
static uint32_t g_prevBtnCode = 0;
static uint8_t  g_hat = HAT_NONE;
static uint8_t  g_prevHat = HAT_NONE;
static int16_t g_axisLX = 0;
static int16_t g_axisLY = 0;
static int16_t g_axisRX = 0;
static int16_t g_axisRY = 0;
static bool g_connected = false;
static const NimBLEAdvertisedDevice *g_advDevice = nullptr;
static NimBLEAddress g_peerAddress;
static NimBLEAddress g_realAddress;

// ==================== BLE 回调 ====================
static void onNotifyGet(NimBLERemoteCharacteristic *pRemoteCharacteristic,
                        uint8_t *pData, size_t length, bool isNotify) {
  if (pRemoteCharacteristic->getUUID() == uuidCharaReport) {
    if (length >= 8) {
      g_axisLX = (int16_t)pData[0] - 128;
      g_axisLY = (int16_t)pData[1] - 128;
      g_axisRX = (int16_t)pData[2] - 128;
      g_axisRY = (int16_t)pData[3] - 128;
      g_hat = pData[4];
      uint32_t raw;
      memcpy(&raw, pData + 4, sizeof(raw));
      g_btnCode = raw >> 8;

#if ENABLE_DEBUG_SERIAL
      static uint32_t lastPrintBtn = 0xFFFFFFFF;
      if (g_btnCode != lastPrintBtn) {
        Serial.printf("[HID] len=%d raw=0x%08X hat=%02X btn=0x%06X\n",
                      length, raw, g_hat, g_btnCode);
        lastPrintBtn = g_btnCode;
      }
#endif
    }
  }
}

// ==================== BLE 管理器类 ====================
class MyBLEManager : public NimBLEScanCallbacks, public NimBLEClientCallbacks {
private:
  bool m_scanDone;
  bool m_hasPeerAddr;

  void onResult(const NimBLEAdvertisedDevice *advertisedDevice) override {
    if (advertisedDevice->isAdvertisingService(uuidServiceHid) &&
        advertisedDevice->getAppearance() == APPEARANCE_GAMEPAD) {

      const uint8_t* rawAddr = advertisedDevice->getAddress().getVal();
      bool isZeroAddr = true;
      for (int i = 0; i < 6; i++) {
        if (rawAddr[i] != 0) { isZeroAddr = false; break; }
      }

      if (isZeroAddr) {
        std::string mfgData = advertisedDevice->getManufacturerData();
        if (mfgData.size() >= 19) {
          uint8_t addrBytes[6];
          for (int i = 0; i < 6; i++) {
            addrBytes[i] = mfgData[18 - i];
          }
          g_realAddress = NimBLEAddress(addrBytes, advertisedDevice->getAddress().getType());
          g_advDevice = advertisedDevice;
          m_scanDone = true;
          NimBLEDevice::getScan()->stop();
          return;
        }
        return;
      }

      g_advDevice = advertisedDevice;
      g_realAddress = advertisedDevice->getAddress();
      m_scanDone = true;
      NimBLEDevice::getScan()->stop();
      Serial.printf(">>> 发现游戏手柄 [%s]\n", g_realAddress.toString().c_str());
    }
  }

  void onConnect(NimBLEClient *pClient) override {
    int rc = 0;
    NimBLEDevice::startSecurity(pClient->getConnHandle(), &rc);
  }

  void onDisconnect(NimBLEClient *pClient, int reason) override {
    Serial.printf("!!! 断开连接 (reason=%d)\n", reason);
    g_connected = false;
  }

  void onAuthenticationComplete(NimBLEConnInfo& connInfo) override {
    if (connInfo.isEncrypted()) {
      Serial.println(">>> 配对成功，连接已加密");
    }
  }

  bool discoverAndSubscribe(NimBLEClient *pClient) {
    auto pService = pClient->getService(uuidServiceHid);
    if (!pService) {
      delay(300);
      pService = pClient->getService(uuidServiceHid);
    }
    if (!pService) {
      Serial.println("!!! 未找到 HID 服务");
      return false;
    }

    bool subOk = false;
    for (auto pChara : pService->getCharacteristics(true)) {
      if (pChara->canNotify()) {
        if (pChara->subscribe(true, onNotifyGet, true)) {
          subOk = true;
        }
      }
    }

    if (!subOk) {
      Serial.println("!!! 没有成功订阅通知特征");
      return false;
    }

    g_peerAddress = pClient->getPeerAddress();
    g_realAddress = g_peerAddress;
    m_hasPeerAddr = true;
    g_connected = true;
    Serial.printf(">>> 游戏手柄已就绪! [%s]\n", g_peerAddress.toString().c_str());
    return true;
  }

  bool connectToServer() {
    if (!g_advDevice) {
      return false;
    }

    NimBLEDevice::deleteBond(g_realAddress);

    NimBLEClient *pClient = nullptr;

    if (NimBLEDevice::getCreatedClientCount()) {
      pClient = NimBLEDevice::getClientByPeerAddress(g_realAddress);
      if (pClient) {
        if (!pClient->connect(g_realAddress, true, false, true)) {
          NimBLEDevice::deleteClient(pClient);
          pClient = nullptr;
        }
      } else {
        pClient = NimBLEDevice::getDisconnectedClient();
      }
    }

    if (!pClient) {
      if (NimBLEDevice::getCreatedClientCount() >= NIMBLE_MAX_CONNECTIONS) {
        NimBLEDevice::deleteClient(NimBLEDevice::getDisconnectedClient());
      }
      pClient = NimBLEDevice::createClient();
      pClient->setClientCallbacks(this, false);
      pClient->setConnectionParams(12, 12, 0, 150);
      pClient->setConnectTimeout(5 * 1000);
      if (!pClient->connect(g_realAddress, true, false, true)) {
        NimBLEDevice::deleteClient(pClient);
        Serial.println("!!! 连接失败");
        return false;
      }
    }

    if (!pClient->isConnected()) {
      if (!pClient->connect(g_realAddress, true, false, true)) {
        Serial.println("!!! 重连失败");
        return false;
      }
    }

    return discoverAndSubscribe(pClient);
  }

public:
  MyBLEManager() : m_scanDone(false), m_hasPeerAddr(false) {}

  void connectExisting() {
    if (!m_hasPeerAddr) {
      return;
    }

    NimBLEDevice::deleteBond(g_realAddress);

    NimBLEClient *pClient = nullptr;

    if (NimBLEDevice::getCreatedClientCount()) {
      pClient = NimBLEDevice::getClientByPeerAddress(g_realAddress);
      if (pClient) {
        if (!pClient->connect(g_realAddress, true, false, true)) {
          NimBLEDevice::deleteClient(pClient);
          pClient = nullptr;
        }
      } else {
        pClient = NimBLEDevice::getDisconnectedClient();
      }
    }

    if (!pClient) {
      if (NimBLEDevice::getCreatedClientCount() >= NIMBLE_MAX_CONNECTIONS) {
        NimBLEDevice::deleteClient(NimBLEDevice::getDisconnectedClient());
      }
      pClient = NimBLEDevice::createClient();
      pClient->setClientCallbacks(this, false);
      pClient->setConnectionParams(12, 12, 0, 150);
      pClient->setConnectTimeout(5 * 1000);
      if (!pClient->connect(g_realAddress, true, false, true)) {
        NimBLEDevice::deleteClient(pClient);
        return;
      }
    }

    if (!pClient->isConnected()) {
      if (!pClient->connect(g_realAddress, true, false, true)) {
        return;
      }
    }

    if (discoverAndSubscribe(pClient)) {
      Serial.println(">>> 连接成功!");
    } else {
      m_hasPeerAddr = false;
    }
  }

  void scanAndConnect() {
    m_scanDone = false;
    g_advDevice = nullptr;

    Serial.println(">>> 开始扫描 BLE 游戏手柄...");
    auto pScan = NimBLEDevice::getScan();
    pScan->setDuplicateFilter(false);
    pScan->setScanCallbacks(this);
    pScan->setInterval(97);
    pScan->setWindow(97);
    pScan->setActiveScan(true);
    pScan->start(30000);

    unsigned long startMs = millis();
    while (!m_scanDone && (millis() - startMs < 30000)) {
      delay(200);
    }

    if (!m_scanDone) {
      Serial.println("!!! 扫描超时");
      pScan->stop();
      return;
    }

    if (connectToServer()) {
      Serial.println(">>> 连接成功!");
    } else {
      Serial.println("!!! 连接失败，请重试");
    }
  }
};

// ==================== 按键工具函数 ====================
inline const char* getHatName(uint8_t hat) {
  switch (hat) {
    case HAT_UP:    return "↑";
    case HAT_UP_RT: return "↗";
    case HAT_RIGHT: return "→";
    case HAT_DN_RT: return "↘";
    case HAT_DOWN:  return "↓";
    case HAT_DN_LT: return "↙";
    case HAT_LEFT:  return "←";
    case HAT_UP_LT: return "↖";
    default:        return "?";
  }
}

inline const char* getBtnName(uint32_t code) {
  switch (code) {
    case BTN_R2:     return "R2";
    case BTN_R2_B:   return "R2";
    case BTN_SELECT: return "Select";
    case BTN_START:  return "Start";
    default:         return nullptr;
  }
}

inline void printGamepadState() {
  if (g_btnCode == g_prevBtnCode && g_hat == g_prevHat) return;

  if (g_btnCode != g_prevBtnCode) {
    uint32_t changed  = g_btnCode ^ g_prevBtnCode;
    uint32_t pressed  = changed & g_btnCode;
    uint32_t released = changed & g_prevBtnCode;

    auto checkBit = [&](uint32_t mask, const char* name) {
      if (pressed & mask)  Serial.printf("  %s 按下\n", name);
      if (released & mask) Serial.printf("  %s 释放\n", name);
    };

    checkBit(BM_A,  "A");
    checkBit(BM_B,  "B");
    checkBit(BM_X,  "X");
    checkBit(BM_Y,  "Y");
    checkBit(BM_L1, "L1");
    checkBit(BM_R1, "R1");
    checkBit(BM_L2, "L2");

    if (g_btnCode != 0) {
      const char* name = getBtnName(g_btnCode);
      if (name) Serial.printf("  %s 按下\n", name);
    } else {
      const char* name = getBtnName(g_prevBtnCode);
      if (name) Serial.printf("  %s 释放\n", name);
    }
  }

  if (g_hat != g_prevHat) {
    if (g_hat != HAT_NONE) {
      Serial.printf("  %s 按下\n", getHatName(g_hat));
    } else {
      Serial.printf("  %s 释放\n", getHatName(g_prevHat));
    }
  }

  g_prevBtnCode = g_btnCode;
  g_prevHat = g_hat;
}

static MyBLEManager *g_bleManager = nullptr;

#endif