#pragma once

#include <Arduino.h>

namespace NormalModeConfig {

constexpr uint8_t MIN_ANCHORS = 2;
constexpr uint16_t SAMPLE_COUNT = 10;

// Anchor discovery runs once during setup and then periodically while idle.
constexpr bool ENABLE_ANCHOR_DISCOVERY = true;
constexpr uint32_t ANCHOR_SCAN_INTERVAL_MS = 5000;

constexpr bool SEND_RAW_SAMPLES = true;
constexpr bool SEND_PROCESSED_DATA = true;

}  // namespace NormalModeConfig
