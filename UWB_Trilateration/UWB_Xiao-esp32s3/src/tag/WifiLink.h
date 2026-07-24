#pragma once

#include <Arduino.h>
#include <WiFi.h>
#include <WebSocketsClient.h>
#include "config/AnchorConfig.h"
#include "config/BuildConfig.h"
#include "config/NetworkConfig.h"
#include "config/SystemLimits.h"
#include "config/modes/NormalModeConfig.h"
#include "Types.h"
#include "IOManager.h"

class WifiLink {
public:
  explicit WifiLink(IOManager& io);

  void begin();
  void loop();

  bool isWifiReady() const;
  bool isWebSocketReady() const;

  void sendNormalTelemetry(
    const AnchorRawData raw[SystemLimits::MAX_ANCHORS],
    const AnchorProcessedData processed[SystemLimits::MAX_ANCHORS],
    const PositionResult& position,
    bool uwbReady
  );

  void sendTestAnchorData(
    uint8_t anchorIndex,
    const AnchorRawData& raw,
    uint16_t samplesRequested
  );

  void sendBlockingError(const String& code, const String& message);

private:
  IOManager& io_;
  WebSocketsClient webSocket_;

  bool wifiReady_ = false;
  bool wsReady_ = false;

  static WifiLink* instance_;
  static void staticWebSocketEvent(WStype_t type, uint8_t* payload, size_t length);
  void webSocketEvent(WStype_t type, uint8_t* payload, size_t length);

  String statusToString(SystemStatus status) const;
  String boolStr(bool value) const;
  void appendInt16Array(String& out, const int16_t* data, uint16_t count) const;
};
