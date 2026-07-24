#pragma once

#include <Arduino.h>
#include "../SystemLimits.h"

namespace TestModeConfig {

constexpr uint16_t SAMPLE_COUNT = 1000;

// Select the anchors used exclusively by test mode.
static const bool ENABLED_ANCHORS[SystemLimits::MAX_ANCHORS] = {
  false,
  true,
  false,
  false
};

}  // namespace TestModeConfig
