#pragma once

#include <Arduino.h>

// Internal RYUW122 driver settings used only during startup, diagnostics, and
// idle anchor discovery. The time-sensitive acquisition path does not use them.
namespace UWBInternalConfig {

constexpr uint16_t AT_TIMEOUT_MS = 850;
constexpr uint16_t WAKE_DELAY_MS = 350;
constexpr uint16_t TAG_RETRY_DELAY_MS = 1000;

constexpr uint16_t ANCHOR_SCAN_RESPONSE_TIMEOUT_MS = 400;
constexpr uint16_t ANCHOR_SCAN_COMMAND_GAP_MS = 75;
constexpr uint16_t RX_LINE_MAX_LENGTH = 192;

}  // namespace UWBInternalConfig
