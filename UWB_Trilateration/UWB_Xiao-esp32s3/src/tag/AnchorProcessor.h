#pragma once

#include <Arduino.h>
#include "config/AnchorConfig.h"
#include "config/ProcessingConfig.h"
#include "config/SystemLimits.h"
#include "Types.h"
#include "IOManager.h"

class AnchorProcessor {
public:
  explicit AnchorProcessor(IOManager& io);

  uint8_t process(
    const bool enabledAnchors[SystemLimits::MAX_ANCHORS],
    const AnchorRawData raw[SystemLimits::MAX_ANCHORS],
    AnchorProcessedData processed[SystemLimits::MAX_ANCHORS]
  );

private:
  IOManager& io_;

  float mean(const int16_t* data, uint16_t count) const;
  float variance(const int16_t* data, uint16_t count, float meanValue) const;
  float correctDistance(float measuredDistanceCm) const;
  float nearFieldActivation(float correctedDistanceCm) const;
  float expectedRssi(float correctedDistanceCm) const;
  float rssiConfidence(float measuredRssi, float expectedRssiValue) const;
};
