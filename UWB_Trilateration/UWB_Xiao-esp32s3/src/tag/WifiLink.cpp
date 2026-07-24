#include "WifiLink.h"

WifiLink* WifiLink::instance_ = nullptr;

WifiLink::WifiLink(IOManager& io) : io_(io) {
  instance_ = this;
}

void WifiLink::begin() {
#if USE_WIFI_WEBSOCKET
  WiFi.mode(WIFI_STA);
  WiFi.begin(NetworkConfig::WIFI_SSID, NetworkConfig::WIFI_PASSWORD);

  io_.logf(
    DebugLevel::Info,
    "Connecting to WiFi SSID=%s",
    NetworkConfig::WIFI_SSID
  );

  const uint32_t startMs = millis();
  while (
    WiFi.status() != WL_CONNECTED &&
    millis() - startMs < NetworkConfig::WIFI_CONNECT_TIMEOUT_MS
  ) {
    delay(100);
  }

  wifiReady_ = WiFi.status() == WL_CONNECTED;

  if (!wifiReady_) {
    io_.log(DebugLevel::Warn, "WiFi not connected; continuing without WebSocket");
    return;
  }

  io_.logf(
    DebugLevel::Info,
    "WiFi connected IP=%s RSSI=%d",
    WiFi.localIP().toString().c_str(),
    WiFi.RSSI()
  );

  webSocket_.begin(
    NetworkConfig::WEBSOCKET_HOST,
    NetworkConfig::WEBSOCKET_PORT,
    NetworkConfig::WEBSOCKET_PATH
  );
  webSocket_.onEvent(WifiLink::staticWebSocketEvent);
  webSocket_.setReconnectInterval(NetworkConfig::WEBSOCKET_RECONNECT_INTERVAL_MS);
#else
  wifiReady_ = false;
  wsReady_ = false;
#endif
}

void WifiLink::loop() {
#if USE_WIFI_WEBSOCKET
  if (wifiReady_) {
    webSocket_.loop();
  }
#endif
}

bool WifiLink::isWifiReady() const {
  return wifiReady_;
}

bool WifiLink::isWebSocketReady() const {
  return wsReady_;
}

void WifiLink::staticWebSocketEvent(
  WStype_t type,
  uint8_t* payload,
  size_t length
) {
  if (instance_) {
    instance_->webSocketEvent(type, payload, length);
  }
}

void WifiLink::webSocketEvent(WStype_t type, uint8_t* payload, size_t length) {
  (void)payload;
  (void)length;

  switch (type) {
    case WStype_CONNECTED:
      wsReady_ = true;
      io_.log(DebugLevel::Info, "WebSocket connected");
      break;

    case WStype_DISCONNECTED:
      wsReady_ = false;
      io_.log(DebugLevel::Warn, "WebSocket disconnected");
      break;

    default:
      break;
  }
}

String WifiLink::boolStr(bool value) const {
  return value ? "true" : "false";
}

String WifiLink::statusToString(SystemStatus status) const {
  switch (status) {
    case SystemStatus::Ok: return "ok";
    case SystemStatus::UwbNotDetected: return "uwb_not_detected";
    case SystemStatus::NotEnoughAnchors: return "not_enough_anchors";
    case SystemStatus::NoAnchorsEnabled: return "no_anchors_enabled";
    case SystemStatus::LmNotConverged: return "lm_not_converged";
    case SystemStatus::SingularGeometry: return "singular_geometry";
    case SystemStatus::NoSamples: return "no_samples";
    default: return "unknown";
  }
}

void WifiLink::appendInt16Array(
  String& out,
  const int16_t* data,
  uint16_t count
) const {
  out += "[";
  for (uint16_t i = 0; i < count; i++) {
    if (i) out += ",";
    out += String(data[i]);
  }
  out += "]";
}

void WifiLink::sendNormalTelemetry(
  const AnchorRawData raw[SystemLimits::MAX_ANCHORS],
  const AnchorProcessedData processed[SystemLimits::MAX_ANCHORS],
  const PositionResult& position,
  bool uwbReady
) {
#if USE_WIFI_WEBSOCKET
  if (!wifiReady_ || !wsReady_) return;

  String msg;
  msg.reserve(5000);

  msg += "{";
  msg += "\"type\":\"telemetry\",";
  msg += "\"mode\":\"normal\",";
  msg += "\"time_ms\":";
  msg += String(millis());
  msg += ",";
  msg += "\"uwb_ready\":";
  msg += boolStr(uwbReady);
  msg += ",";

  msg += "\"wifi\":{";
  msg += "\"connected\":";
  msg += boolStr(wifiReady_);
  msg += ",";
  msg += "\"websocket\":";
  msg += boolStr(wsReady_);
  msg += ",";
  msg += "\"rssi\":";
  msg += String(WiFi.RSSI());
  msg += ",";
  msg += "\"ip\":\"";
  msg += WiFi.localIP().toString();
  msg += "\"";
  msg += "},";

  msg += "\"position\":{";
  msg += "\"x\":";
  msg += String(position.x, 3);
  msg += ",";
  msg += "\"y\":";
  msg += String(position.y, 3);
  msg += ",";
  msg += "\"valid\":";
  msg += boolStr(position.valid);
  msg += ",";
  msg += "\"converged\":";
  msg += boolStr(position.converged);
  msg += ",";
  msg += "\"iterations\":";
  msg += String(position.iterations);
  msg += ",";
  msg += "\"lambda\":";
  msg += String(position.lambda, 6);
  msg += ",";
  msg += "\"cost\":";
  msg += String(position.cost, 6);
  msg += ",";
  msg += "\"status\":\"";
  msg += statusToString(position.status);
  msg += "\"";
  msg += "},";

  msg += "\"metrics\":{";
  msg += "\"active_anchors\":";
  msg += String(position.activeAnchors);
  msg += ",";
  msg += "\"confidence\":";
  msg += String(position.confidence, 4);
  msg += ",";
  msg += "\"gdop\":";
  msg += String(position.gdop, 4);
  msg += ",";
  msg += "\"geometry00\":";
  msg += String(position.geometry00, 8);
  msg += ",";
  msg += "\"geometry01\":";
  msg += String(position.geometry01, 8);
  msg += ",";
  msg += "\"geometry11\":";
  msg += String(position.geometry11, 8);
  msg += ",";
  msg += "\"geometry_det\":";
  msg += String(position.geometryDet, 8);
  msg += ",";
  msg += "\"geometry_trace\":";
  msg += String(position.geometryTrace, 8);
  msg += ",";
  msg += "\"geometry_condition\":";
  msg += String(position.geometryCondition, 4);
  msg += ",";
  msg += "\"geometry_quality\":";
  msg += String(position.geometryQuality, 6);
  msg += ",";
  msg += "\"weighted_condition\":";
  msg += String(position.weightedCondition, 4);
  msg += "},";

  msg += "\"anchors\":[";
  for (uint8_t i = 0; i < SystemLimits::MAX_ANCHORS; i++) {
    if (i) msg += ",";

    msg += "{";
    msg += "\"id\":";
    msg += String(i);
    msg += ",";
    msg += "\"name\":\"";
    msg += AnchorConfig::ADDRESS[i];
    msg += "\",";
    msg += "\"configured\":";
    msg += boolStr(raw[i].configured);
    msg += ",";
    msg += "\"detected\":";
    msg += boolStr(raw[i].detected);
    msg += ",";
    msg += "\"sample_count\":";
    msg += String(raw[i].sampleCount);

    if (NormalModeConfig::SEND_PROCESSED_DATA) {
      msg += ",";
      msg += "\"usable\":";
      msg += boolStr(processed[i].usable);
      msg += ",";
      msg += "\"dist_raw_mean\":";
      msg += String(processed[i].rawDistanceMean, 3);
      msg += ",";
      msg += "\"dist_corrected_mean\":";
      msg += String(processed[i].distanceMean, 3);
      msg += ",";
      msg += "\"dist_sample_var\":";
      msg += String(processed[i].distanceVariance, 6);
      msg += ",";
      msg += "\"dist_sample_sigma\":";
      msg += String(processed[i].distanceSigma, 3);
      msg += ",";
      msg += "\"modeled_repeatability_var\":";
      msg += String(processed[i].modeledRepeatabilityVariance, 6);
      msg += ",";
      msg += "\"correction_model_var\":";
      msg += String(processed[i].correctionModelVariance, 6);
      msg += ",";
      msg += "\"effective_var\":";
      msg += String(processed[i].effectiveVariance, 6);
      msg += ",";
      msg += "\"effective_sigma\":";
      msg += String(processed[i].effectiveSigma, 3);
      msg += ",";
      msg += "\"near_field_activation\":";
      msg += String(processed[i].nearFieldActivation, 4);
      msg += ",";
      msg += "\"rssi_mean\":";
      msg += String(processed[i].rssiMean, 3);
      msg += ",";
      msg += "\"rssi_var\":";
      msg += String(processed[i].rssiVariance, 6);
      msg += ",";
      msg += "\"rssi_expected\":";
      msg += String(processed[i].expectedRssi, 3);
      msg += ",";
      msg += "\"rssi_residual\":";
      msg += String(processed[i].rssiResidual, 3);
      msg += ",";
      msg += "\"rssi_confidence\":";
      msg += String(processed[i].rssiConfidence, 4);
      msg += ",";
      msg += "\"valid_samples\":";
      msg += String(processed[i].validSamples);
      msg += ",";
      msg += "\"inverse_variance_weight\":";
      msg += String(processed[i].inverseVarianceWeight, 8);
      msg += ",";
      msg += "\"measurement_weight\":";
      msg += String(processed[i].measurementWeight, 8);
      msg += ",";
      msg += "\"robust_confidence\":";
      msg += String(processed[i].robustConfidence, 4);
      msg += ",";
      msg += "\"effective_weight\":";
      msg += String(processed[i].effectiveWeight, 8);
    }

    if (NormalModeConfig::SEND_RAW_SAMPLES) {
      msg += ",";
      msg += "\"raw_dist\":";
      appendInt16Array(msg, raw[i].dist, raw[i].sampleCount);
      msg += ",";
      msg += "\"raw_rssi\":";
      appendInt16Array(msg, raw[i].rssi, raw[i].sampleCount);
    }

    msg += "}";
  }
  msg += "]";
  msg += "}";

  webSocket_.sendTXT(msg);
#else
  (void)raw;
  (void)processed;
  (void)position;
  (void)uwbReady;
#endif
}

void WifiLink::sendTestAnchorData(
  uint8_t anchorIndex,
  const AnchorRawData& raw,
  uint16_t samplesRequested
) {
  if (anchorIndex >= SystemLimits::MAX_ANCHORS) return;

  String msg;
  const size_t estimatedSize =
    160U + static_cast<size_t>(raw.sampleCount) * 12U;
  msg.reserve(estimatedSize);

  msg += "{";
  msg += "\"mode\":\"test\",";
  msg += "\"anchor\":\"";
  msg += AnchorConfig::ADDRESS[anchorIndex];
  msg += "\",";
  msg += "\"samplesRequested\":";
  msg += String(samplesRequested);
  msg += ",";
  msg += "\"samplesReceived\":";
  msg += String(raw.sampleCount);
  msg += ",";
  msg += "\"distance\":";
  appendInt16Array(msg, raw.dist, raw.sampleCount);
  msg += ",";
  msg += "\"rssi\":";
  appendInt16Array(msg, raw.rssi, raw.sampleCount);
  msg += "}";

  // Test data is emitted only after the full acquisition has finished.
  io_.writeDataLine(msg);

#if USE_WIFI_WEBSOCKET
  if (wifiReady_ && wsReady_) {
    webSocket_.sendTXT(msg);
  }
#endif
}

void WifiLink::sendBlockingError(const String& code, const String& message) {
#if USE_WIFI_WEBSOCKET
  if (!wifiReady_ || !wsReady_) return;

  String msg;
  msg.reserve(256);

  msg += "{";
  msg += "\"type\":\"blocking_error\",";
  msg += "\"time_ms\":";
  msg += String(millis());
  msg += ",";
  msg += "\"code\":\"";
  msg += code;
  msg += "\",";
  msg += "\"message\":\"";
  msg += message;
  msg += "\"";
  msg += "}";

  webSocket_.sendTXT(msg);
#else
  (void)code;
  (void)message;
#endif
}
