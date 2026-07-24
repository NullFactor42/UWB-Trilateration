#pragma once

#include <Arduino.h>
#include "config/ActiveModeConfig.h"
#include "config/AnchorConfig.h"
#include "config/HardwareConfig.h"
#include "config/SystemLimits.h"
#include "config/UWBConfig.h"
#include "Types.h"
#include "IOManager.h"

class UWBManager {
public:
  explicit UWBManager(IOManager& io);

  void begin();
  bool pingTag();

  bool startAnchorScan(
    const bool enabledAnchors[SystemLimits::MAX_ANCHORS]
  );
  bool updateAnchorScan(
    bool detectedAnchors[SystemLimits::MAX_ANCHORS],
    uint8_t& detectedCount
  );
  bool isAnchorScanActive() const;
  void cancelAnchorScan();

  // Non-blocking acquisition. The first request is sent immediately.
  // updateAcquisition() must be called continuously from loop(). It returns
  // true once, after the final response interval has elapsed.
  void startAcquisition(
    const bool enabledAnchors[SystemLimits::MAX_ANCHORS],
    AnchorRawData raw[SystemLimits::MAX_ANCHORS],
    uint16_t samplesPerAnchor
  );
  bool updateAcquisition();

  bool isAcquiring() const;
  bool acquisitionHasSamples() const;
  uint32_t acquisitionRequestsSent() const;

  void clearSerial();
  void purgeSerial(uint16_t durationMs);

private:
  enum class AnchorScanPhase : uint8_t {
    Idle = 0,
    WaitingResponse,
    CommandGap
  };

  IOManager& io_;

  // Diagnostic helpers may use blocking read windows because they are never
  // called from the time-sensitive acquisition path.
  bool readLine(String& line, uint16_t timeoutMs);
  bool parseLine(const String& line, int& idx, int16_t& distance, int16_t& rssi);

  bool anchorScanActive_ = false;
  bool anchorScanEnabled_[SystemLimits::MAX_ANCHORS] = {false};
  bool anchorScanDetected_[SystemLimits::MAX_ANCHORS] = {false};
  uint8_t anchorScanCurrentIndex_ = 0;
  bool anchorScanCurrentDetected_ = false;
  uint32_t anchorScanPhaseStartedMs_ = 0;
  AnchorScanPhase anchorScanPhase_ = AnchorScanPhase::Idle;
  String anchorScanRxLine_;

  bool sendCurrentAnchorScanRequest();
  void consumeAnchorScanRx();
  void processAnchorScanLine(const String& line);
  bool finishAnchorScan(
    bool detectedAnchors[SystemLimits::MAX_ANCHORS],
    uint8_t& detectedCount
  );

  bool acquisitionActive_ = false;
  bool acquisitionGotAny_ = false;
  bool acquisitionAnchors_[SystemLimits::MAX_ANCHORS] = {false};
  AnchorRawData* acquisitionRaw_ = nullptr;

  uint16_t acquisitionSamplesPerAnchor_ = 0;
  uint16_t acquisitionRound_ = 0;
  uint8_t acquisitionNextAnchor_ = 0;
  uint32_t acquisitionTotalRequests_ = 0;
  uint32_t acquisitionSentRequests_ = 0;
  uint32_t acquisitionLastRequestMs_ = 0;

  String acquisitionRxLine_;

  bool sendNextAcquisitionRequest();
  void consumeAcquisitionRx();
  void processAcquisitionLine(const String& line);
};
