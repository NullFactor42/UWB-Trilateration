#pragma once

#include <Arduino.h>
#include "SystemLimits.h"

namespace AnchorConfig {

static const char* const ADDRESS[SystemLimits::MAX_ANCHORS] = {
  "UWBAnc1",
  "UWBAnc2",
  "UWBAnc3",
  "UWBAnc4"
};

static const float X_CM[SystemLimits::MAX_ANCHORS] = {
  -210.0f,
  -210.0f,
   210.0f,
   210.0f
};

static const float Y_CM[SystemLimits::MAX_ANCHORS] = {
   120.0f,
  -120.0f,
  -120.0f,
   120.0f
};

// Optional per-module correction applied after the shared distance model.
static const float DISTANCE_OFFSET_CM[SystemLimits::MAX_ANCHORS] = {
  0.0f,
  0.0f,
  0.0f,
  0.0f
};

// Relative repeatability factors estimated from the current test set.
// Keep these values associated with the physical modules, not UART addresses
// that may be reassigned during experiments.
static const float DISTANCE_STD_SCALE[SystemLimits::MAX_ANCHORS] = {
  0.947f,
  0.953f,
  1.094f,
  0.999f
};

}  // namespace AnchorConfig
