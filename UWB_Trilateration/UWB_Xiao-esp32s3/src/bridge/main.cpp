#include <Arduino.h>
#include <WiFi.h>
#include <WebSocketsServer.h>

// This ESP32-S3 creates a local access point and receives JSON from the TAG.
// Every WebSocket text message is forwarded to the PC through Serial.

static const char* AP_SSID = "UWB_BRIDGE";
static const char* AP_PASS = "CHANGE_ME_123";
static constexpr uint16_t WS_PORT = 81;

WebSocketsServer webSocket(WS_PORT);

static void webSocketEvent(
  uint8_t clientNumber,
  WStype_t type,
  uint8_t* payload,
  size_t length
) {
  switch (type) {
    case WStype_CONNECTED: {
      IPAddress ip = webSocket.remoteIP(clientNumber);
      Serial.printf(
        "[WS] Client %u connected from %u.%u.%u.%u\n",
        clientNumber,
        ip[0],
        ip[1],
        ip[2],
        ip[3]
      );
      break;
    }

    case WStype_DISCONNECTED:
      Serial.printf("[WS] Client %u disconnected\n", clientNumber);
      break;

    case WStype_TEXT:
      Serial.write(payload, length);
      Serial.println();
      break;

    default:
      break;
  }
}

void setup() {
  Serial.begin(115200);
  delay(200);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);

  Serial.println();
  Serial.println("UWB receiver bridge ready");
  Serial.printf("AP SSID: %s\n", AP_SSID);
  Serial.printf("AP IP: %s\n", WiFi.softAPIP().toString().c_str());
  Serial.printf("WebSocket port: %u\n", WS_PORT);

  webSocket.begin();
  webSocket.onEvent(webSocketEvent);
}

void loop() {
  webSocket.loop();
}
