#pragma once

#include <Arduino.h>
#include "../SystemLimits.h"

namespace TestModeConfig {

constexpr uint16_t SAMPLE_COUNT = 100;

// Select the anchors used exclusively by test mode.
static const bool ENABLED_ANCHORS[SystemLimits::MAX_ANCHORS] = {
  true,
  true,
  true,
  true
};

}  // namespace TestModeConfig
