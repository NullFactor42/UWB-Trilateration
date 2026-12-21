#pragma once

#include <Arduino.h>

namespace NetworkConfig {

constexpr char WIFI_SSID[] = "UWB_BRIDGE";
constexpr char WIFI_PASSWORD[] = "CHANGE_ME_123";

constexpr char WEBSOCKET_HOST[] = "192.168.4.1";
constexpr uint16_t WEBSOCKET_PORT = 81;
constexpr char WEBSOCKET_PATH[] = "/";

constexpr uint32_t WIFI_CONNECT_TIMEOUT_MS = 10000;
constexpr uint32_t WEBSOCKET_RECONNECT_INTERVAL_MS = 1000;

}  // namespace NetworkConfig
