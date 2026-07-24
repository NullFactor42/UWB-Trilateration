#pragma once

#include <Arduino.h>

namespace HardwareConfig {

constexpr uint32_t SERIAL_BAUD = 115200;

constexpr int UWB_RX_PIN = D7;
constexpr int UWB_TX_PIN = D6;
constexpr int BUTTON_PIN = D0;
constexpr int LED_PIN = D1;

}  // namespace HardwareConfig
