#include "UWBManager.h"
#include "config/internal/UWBInternalConfig.h"

UWBManager::UWBManager(IOManager& io) : io_(io) {
  acquisitionRxLine_.reserve(UWBInternalConfig::RX_LINE_MAX_LENGTH);
  anchorScanRxLine_.reserve(UWBInternalConfig::RX_LINE_MAX_LENGTH);
}

void UWBManager::begin() {
  Serial1.begin(
    UWBConfig::BAUD_RATE,
    SERIAL_8N1,
    HardwareConfig::UWB_RX_PIN,
    HardwareConfig::UWB_TX_PIN
  );
  delay(UWBInternalConfig::WAKE_DELAY_MS);

  Serial1.print("\r\n");
  delay(50);
  clearSerial();
  delay(10);

  io_.log(DebugLevel::Info, "UWB UART initialized");
}

void UWBManager::clearSerial() {
  while (Serial1.available()) {
    Serial1.read();
  }
}

void UWBManager::purgeSerial(uint16_t durationMs) {
  const uint32_t startMs = millis();
  while (millis() - startMs < durationMs) {
    clearSerial();
    delay(2);
  }
}

bool UWBManager::readLine(String& line, uint16_t timeoutMs) {
  line = "";
  const uint32_t startMs = millis();

  while (millis() - startMs < timeoutMs) {
    while (Serial1.available()) {
      const char c = static_cast<char>(Serial1.read());

      if (c == '\r') continue;

      if (c == '\n') {
        line.trim();
        if (line.length() > 0) return true;
        line = "";
        continue;
      }

      line += c;
    }
    delay(1);
  }

  line.trim();
  return line.length() > 0;
}

bool UWBManager::pingTag() {
  if (acquisitionActive_ || anchorScanActive_) return false;

  clearSerial();
  Serial1.print("AT\r\n");

  String line;
  const uint32_t startMs = millis();
  bool sawResponse = false;

  while (millis() - startMs < UWBInternalConfig::AT_TIMEOUT_MS) {
    const uint32_t elapsed = millis() - startMs;
    const uint16_t remaining = elapsed < UWBInternalConfig::AT_TIMEOUT_MS
      ? UWBInternalConfig::AT_TIMEOUT_MS - elapsed
      : 0;

    if (remaining == 0 || !readLine(line, remaining)) break;

    sawResponse = true;
    String normalizedLine = line;
    normalizedLine.toUpperCase();

    if (normalizedLine.indexOf("+OK") >= 0 || normalizedLine == "OK") {
      io_.log(DebugLevel::Info, "UWB UART detected with +OK response");
      return true;
    }

    if (normalizedLine.indexOf("+ERR=") >= 0) {
      io_.logf(DebugLevel::Warn, "UWB AT returned error: %s", line.c_str());
    } else {
      io_.logf(DebugLevel::Warn, "Unexpected UWB AT response: %s", line.c_str());
    }
  }

  if (!sawResponse) {
    io_.log(DebugLevel::Warn, "UWB AT ping timed out");
  }

  return false;
}

bool UWBManager::startAnchorScan(
  const bool enabledAnchors[SystemLimits::MAX_ANCHORS]
) {
  if (acquisitionActive_ || anchorScanActive_) return false;

  bool hasEnabledAnchor = false;
  for (uint8_t i = 0; i < SystemLimits::MAX_ANCHORS; i++) {
    anchorScanEnabled_[i] = enabledAnchors[i];
    anchorScanDetected_[i] = false;
    if (enabledAnchors[i]) hasEnabledAnchor = true;
  }

  if (!hasEnabledAnchor) return false;

  clearSerial();
  anchorScanRxLine_ = "";
  anchorScanCurrentIndex_ = 0;
  anchorScanCurrentDetected_ = false;
  anchorScanPhase_ = AnchorScanPhase::Idle;
  anchorScanActive_ = true;

  return sendCurrentAnchorScanRequest();
}

bool UWBManager::sendCurrentAnchorScanRequest() {
  while (
    anchorScanCurrentIndex_ < SystemLimits::MAX_ANCHORS &&
    !anchorScanEnabled_[anchorScanCurrentIndex_]
  ) {
    anchorScanCurrentIndex_++;
  }

  if (anchorScanCurrentIndex_ >= SystemLimits::MAX_ANCHORS) {
    return false;
  }

  clearSerial();
  anchorScanRxLine_ = "";
  anchorScanCurrentDetected_ = false;

  Serial1.printf(
    "AT+ANCHOR_SEND=%s,2,TG\r\n",
    AnchorConfig::ADDRESS[anchorScanCurrentIndex_]
  );

  anchorScanPhaseStartedMs_ = millis();
  anchorScanPhase_ = AnchorScanPhase::WaitingResponse;
  return true;
}

void UWBManager::consumeAnchorScanRx() {
  while (Serial1.available()) {
    const char c = static_cast<char>(Serial1.read());

    if (c == '\r') continue;

    if (c == '\n') {
      anchorScanRxLine_.trim();

      if (anchorScanRxLine_.length() > 0) {
        processAnchorScanLine(anchorScanRxLine_);
      }

      anchorScanRxLine_ = "";
      continue;
    }

    if (anchorScanRxLine_.length() < UWBInternalConfig::RX_LINE_MAX_LENGTH) {
      anchorScanRxLine_ += c;
    } else {
      anchorScanRxLine_ = "";
    }
  }
}

void UWBManager::processAnchorScanLine(const String& line) {
  int anchorIndex = -1;
  int16_t distance = 0;
  int16_t rssi = 0;

  if (!parseLine(line, anchorIndex, distance, rssi)) return;

  (void)distance;
  (void)rssi;

  if (anchorIndex == anchorScanCurrentIndex_) {
    anchorScanCurrentDetected_ = true;
    anchorScanDetected_[anchorScanCurrentIndex_] = true;
  }
}

bool UWBManager::finishAnchorScan(
  bool detectedAnchors[SystemLimits::MAX_ANCHORS],
  uint8_t& detectedCount
) {
  detectedCount = 0;

  for (uint8_t i = 0; i < SystemLimits::MAX_ANCHORS; i++) {
    detectedAnchors[i] = anchorScanDetected_[i];
    if (detectedAnchors[i]) detectedCount++;
  }

  anchorScanActive_ = false;
  anchorScanPhase_ = AnchorScanPhase::Idle;
  anchorScanRxLine_ = "";
  clearSerial();
  return true;
}

bool UWBManager::updateAnchorScan(
  bool detectedAnchors[SystemLimits::MAX_ANCHORS],
  uint8_t& detectedCount
) {
  if (!anchorScanActive_) return false;

  if (anchorScanPhase_ == AnchorScanPhase::WaitingResponse) {
    consumeAnchorScanRx();

    const bool timedOut =
      millis() - anchorScanPhaseStartedMs_ >=
      UWBInternalConfig::ANCHOR_SCAN_RESPONSE_TIMEOUT_MS;

    if (!anchorScanCurrentDetected_ && !timedOut) return false;

    if (timedOut && !anchorScanCurrentDetected_) {
      anchorScanRxLine_.trim();
      if (anchorScanRxLine_.length() > 0) {
        processAnchorScanLine(anchorScanRxLine_);
        anchorScanRxLine_ = "";
      }
    }

    if (anchorScanCurrentDetected_) {
      io_.logf(
        DebugLevel::Info,
        "Anchor %s detected",
        AnchorConfig::ADDRESS[anchorScanCurrentIndex_]
      );
    } else {
      io_.logf(
        DebugLevel::Warn,
        "Anchor %s did not answer during discovery",
        AnchorConfig::ADDRESS[anchorScanCurrentIndex_]
      );
    }

    anchorScanPhase_ = AnchorScanPhase::CommandGap;
    anchorScanPhaseStartedMs_ = millis();
    return false;
  }

  if (anchorScanPhase_ == AnchorScanPhase::CommandGap) {
    if (
      millis() - anchorScanPhaseStartedMs_ <
      UWBInternalConfig::ANCHOR_SCAN_COMMAND_GAP_MS
    ) {
      return false;
    }

    anchorScanCurrentIndex_++;
    if (sendCurrentAnchorScanRequest()) return false;

    return finishAnchorScan(detectedAnchors, detectedCount);
  }

  return false;
}

bool UWBManager::isAnchorScanActive() const {
  return anchorScanActive_;
}

void UWBManager::cancelAnchorScan() {
  if (!anchorScanActive_) return;

  anchorScanActive_ = false;
  anchorScanPhase_ = AnchorScanPhase::Idle;
  anchorScanRxLine_ = "";
  clearSerial();
}

void UWBManager::startAcquisition(
  const bool enabledAnchors[SystemLimits::MAX_ANCHORS],
  AnchorRawData raw[SystemLimits::MAX_ANCHORS],
  uint16_t samplesPerAnchor
) {
  if (acquisitionActive_) return;

  cancelAnchorScan();

  acquisitionRaw_ = raw;
  acquisitionGotAny_ = false;
  acquisitionSamplesPerAnchor_ = min(samplesPerAnchor, ActiveModeConfig::SAMPLE_CAPACITY);
  acquisitionRound_ = 0;
  acquisitionNextAnchor_ = 0;
  acquisitionTotalRequests_ = 0;
  acquisitionSentRequests_ = 0;
  acquisitionRxLine_ = "";

  clearSerial();

  uint8_t enabledCount = 0;
  for (uint8_t i = 0; i < SystemLimits::MAX_ANCHORS; i++) {
    acquisitionAnchors_[i] = enabledAnchors[i];

    raw[i].configured = enabledAnchors[i];
    raw[i].detected = false;
    raw[i].sampleCount = 0;

    if (enabledAnchors[i]) enabledCount++;
  }

  acquisitionTotalRequests_ =
    static_cast<uint32_t>(enabledCount) * acquisitionSamplesPerAnchor_;

  acquisitionActive_ = acquisitionTotalRequests_ > 0;
  if (!acquisitionActive_) return;

  // The first request is immediate. From this point onward, the acquisition
  // path uses no delay, timeout, retry, or blocking read.
  sendNextAcquisitionRequest();
}

bool UWBManager::updateAcquisition() {
  if (!acquisitionActive_) return false;

  // Consume only bytes already present in the UART FIFO.
  consumeAcquisitionRx();

  const uint32_t elapsed = millis() - acquisitionLastRequestMs_;
  if (elapsed < UWBConfig::REQUEST_INTERVAL_MS) {
    return false;
  }

  // Consume once more immediately before the next request.
  consumeAcquisitionRx();

  if (sendNextAcquisitionRequest()) {
    return false;
  }

  // The last request receives exactly one configured response interval.
  consumeAcquisitionRx();

  // Parse a complete residual message even if its final newline was omitted.
  acquisitionRxLine_.trim();
  if (acquisitionRxLine_.length() > 0) {
    processAcquisitionLine(acquisitionRxLine_);
    acquisitionRxLine_ = "";
  }

  acquisitionActive_ = false;
  return true;
}

bool UWBManager::isAcquiring() const {
  return acquisitionActive_;
}

bool UWBManager::acquisitionHasSamples() const {
  return acquisitionGotAny_;
}

uint32_t UWBManager::acquisitionRequestsSent() const {
  return acquisitionSentRequests_;
}

bool UWBManager::sendNextAcquisitionRequest() {
  while (acquisitionRound_ < acquisitionSamplesPerAnchor_) {
    while (acquisitionNextAnchor_ < SystemLimits::MAX_ANCHORS) {
      const uint8_t anchorIndex = acquisitionNextAnchor_++;
      if (!acquisitionAnchors_[anchorIndex]) continue;

      Serial1.printf(
        "AT+ANCHOR_SEND=%s,2,TG\r\n",
        AnchorConfig::ADDRESS[anchorIndex]
      );
      acquisitionSentRequests_++;
      acquisitionLastRequestMs_ = millis();
      return true;
    }

    acquisitionRound_++;
    acquisitionNextAnchor_ = 0;
  }

  return false;
}

void UWBManager::consumeAcquisitionRx() {
  while (Serial1.available()) {
    const char c = static_cast<char>(Serial1.read());

    if (c == '\r') continue;

    if (c == '\n') {
      acquisitionRxLine_.trim();

      if (acquisitionRxLine_.length() > 0) {
        processAcquisitionLine(acquisitionRxLine_);
      }

      acquisitionRxLine_ = "";
      continue;
    }

    if (acquisitionRxLine_.length() < UWBInternalConfig::RX_LINE_MAX_LENGTH) {
      acquisitionRxLine_ += c;
    } else {
      // Discard an unterminated or corrupted line without pausing acquisition.
      acquisitionRxLine_ = "";
    }
  }
}

void UWBManager::processAcquisitionLine(const String& line) {
  int anchorIndex = -1;
  int16_t distance = 0;
  int16_t rssi = 0;

  if (!parseLine(line, anchorIndex, distance, rssi)) {
    // Ignore OK, ERR, command echoes, and unrelated residual text.
    return;
  }

  if (anchorIndex < 0 || anchorIndex >= SystemLimits::MAX_ANCHORS) return;
  if (!acquisitionAnchors_[anchorIndex]) return;
  if (acquisitionRaw_ == nullptr) return;

  AnchorRawData& anchor = acquisitionRaw_[anchorIndex];
  if (anchor.sampleCount >= acquisitionSamplesPerAnchor_) return;
  if (anchor.sampleCount >= ActiveModeConfig::SAMPLE_CAPACITY) return;

  const uint16_t sampleIndex = anchor.sampleCount;
  anchor.dist[sampleIndex] = distance;
  anchor.rssi[sampleIndex] = rssi;
  anchor.sampleCount++;
  anchor.detected = true;
  acquisitionGotAny_ = true;
}

bool UWBManager::parseLine(
  const String& lineIn,
  int& idx,
  int16_t& distance,
  int16_t& rssi
) {
  String line = lineIn;
  line.trim();

  const int token = line.indexOf("+ANCHOR_RCV=");
  if (token < 0) return false;

  line = line.substring(token + String("+ANCHOR_RCV=").length());
  line.trim();

  const int p1 = line.indexOf(',');
  const int p2 = line.indexOf(',', p1 + 1);
  const int p3 = line.indexOf(',', p2 + 1);
  const int p4 = line.indexOf(',', p3 + 1);

  if (p1 < 0 || p2 < 0 || p3 < 0 || p4 < 0) {
    return false;
  }

  String name = line.substring(0, p1);
  name.trim();

  idx = -1;
  for (uint8_t i = 0; i < SystemLimits::MAX_ANCHORS; i++) {
    if (name == AnchorConfig::ADDRESS[i]) {
      idx = i;
      break;
    }
  }

  if (idx < 0) return false;

  const long parsedDistance = line.substring(p3 + 1, p4).toInt();

  String rssiString = line.substring(p4 + 1);
  rssiString.trim();
  const long parsedRssi = rssiString.toInt();

  distance = static_cast<int16_t>(constrain(parsedDistance, -32768L, 32767L));
  rssi = static_cast<int16_t>(constrain(parsedRssi, -32768L, 32767L));
  return true;
}
