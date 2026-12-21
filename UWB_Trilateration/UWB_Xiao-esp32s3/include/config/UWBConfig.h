#pragma once

#include <Arduino.h>

namespace UWBConfig {

constexpr uint32_t BAUD_RATE = 115200;

// This is the only timing interval used during time-sensitive acquisition.
// The acquisition path does not use delays, timeouts, retries, or blocking reads.
constexpr uint32_t REQUEST_INTERVAL_MS = 81;

}  // namespace UWBConfig
