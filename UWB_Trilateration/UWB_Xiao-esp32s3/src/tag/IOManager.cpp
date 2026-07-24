#include "IOManager.h"
#include <stdarg.h>

IOManager::IOManager()
#if USE_DISPLAY
  : display_(DisplayConfig::WIDTH, DisplayConfig::HEIGHT, &Wire, -1)
#endif
{
}

void IOManager::begin() {
#if USE_SERIAL_OUTPUT
  Serial.begin(HardwareConfig::SERIAL_BAUD);
  delay(50);
  serialReady_ = true;
  Serial.println();
  Serial.println("Serial output ready");
#else
  serialReady_ = false;
#endif

#if USE_DISPLAY
  if (display_.begin(SSD1306_SWITCHCAPVCC, DisplayConfig::I2C_ADDRESS)) {
    displayReady_ = true;
    display_.clearDisplay();
    display_.setTextColor(SSD1306_WHITE);
    display_.setTextSize(1);
    display_.setCursor(0, 0);
    display_.println("UWB Positioning");
    display_.println("Initializing...");
    display_.display();
  } else {
    displayReady_ = false;
    log(DebugLevel::Warn, "Display not found; continuing without it");
  }
#else
  displayReady_ = false;
#endif
}

bool IOManager::isSerialReady() const {
  return serialReady_;
}

bool IOManager::isDisplayReady() const {
  return displayReady_;
}

bool IOManager::shouldPrint(DebugLevel level) const {
  return static_cast<uint8_t>(level) <= DEBUG_LEVEL;
}

const char* IOManager::levelName(DebugLevel level) const {
  switch (level) {
    case DebugLevel::Error: return "ERROR";
    case DebugLevel::Warn: return "WARN";
    case DebugLevel::Info: return "INFO";
    case DebugLevel::Verbose: return "VERBOSE";
    default: return "LOG";
  }
}

const char* IOManager::modeName(RunMode mode) const {
  switch (mode) {
    case RunMode::Normal: return "NORMAL";
    case RunMode::Test: return "TEST";
    default: return "UNKNOWN";
  }
}

void IOManager::log(DebugLevel level, const String& msg) {
#if USE_SERIAL_OUTPUT
  if (serialReady_ && shouldPrint(level)) {
    Serial.print("[");
    Serial.print(levelName(level));
    Serial.print("] ");
    Serial.println(msg);
  }
#else
  (void)level;
  (void)msg;
#endif
}

void IOManager::logf(DebugLevel level, const char* fmt, ...) {
#if USE_SERIAL_OUTPUT
  if (!serialReady_ || !shouldPrint(level)) return;

  char buffer[256];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buffer, sizeof(buffer), fmt, args);
  va_end(args);

  log(level, String(buffer));
#else
  (void)level;
  (void)fmt;
#endif
}

void IOManager::writeDataLine(const String& data) {
#if USE_SERIAL_OUTPUT
  if (serialReady_) {
    Serial.println(data);
  }
#else
  (void)data;
#endif
}

void IOManager::showBoot(const String& line1, const String& line2) {
#if USE_DISPLAY
  if (!displayReady_) return;

  display_.clearDisplay();
  display_.setTextColor(SSD1306_WHITE);
  display_.setTextSize(1);
  display_.setCursor(0, 0);
  display_.println(line1);
  display_.println(line2);
  display_.display();
#else
  (void)line1;
  (void)line2;
#endif
}

void IOManager::showSetupStage(
  const String& line1,
  const String& line2,
  const String& line3
) {
#if USE_DISPLAY
  if (!displayReady_) return;

  display_.clearDisplay();
  display_.setTextColor(SSD1306_WHITE);
  display_.setTextSize(1);
  display_.setCursor(0, 0);
  display_.println("UWB Positioning");
  display_.println(line1);
  if (line2.length() > 0) display_.println(line2);
  if (line3.length() > 0) display_.println(line3);
  display_.display();
#else
  (void)line1;
  (void)line2;
  (void)line3;
#endif
}

void IOManager::showReady(
  RunMode mode,
  uint8_t anchorCount,
  uint8_t configuredAnchorCount,
  uint16_t sampleCount,
  bool uwbReady,
  bool wifiReady,
  bool websocketReady,
  bool canStart
) {
#if USE_DISPLAY
  if (!displayReady_) return;

  // Wi-Fi remains an internal transport detail. The user-facing display
  // reports only the WebSocket link used by the application.
  (void)wifiReady;

  display_.clearDisplay();
  display_.setTextColor(SSD1306_WHITE);
  display_.setTextSize(1);
  display_.setCursor(0, 0);

  display_.printf("READY %s\n", modeName(mode));

  if (mode == RunMode::Test) {
    display_.printf("A:%u N:%u\n", anchorCount, sampleCount);
  } else {
    display_.printf("Anchors:%u/%u\n", anchorCount, configuredAnchorCount);
  }

  display_.printf(
    "Tag:%s WS:%s\n",
    uwbReady ? "OK" : "ERR",
    websocketReady ? "OK" : "--"
  );

  display_.println(canStart ? "Hold button 1s" : "Waiting anchors");
  display_.display();
#else
  (void)mode;
  (void)anchorCount;
  (void)configuredAnchorCount;
  (void)sampleCount;
  (void)uwbReady;
  (void)wifiReady;
  (void)websocketReady;
  (void)canStart;
#endif
}

void IOManager::showAcquisition(RunMode mode) {
#if USE_DISPLAY
  if (!displayReady_) return;

  display_.clearDisplay();
  display_.setTextColor(SSD1306_WHITE);
  display_.setTextSize(1);
  display_.setCursor(0, 0);
  display_.printf("%s RUNNING\n", modeName(mode));
  display_.println("UWB acquisition");
  display_.println("Do not interrupt");
  display_.display();
#else
  (void)mode;
#endif
}

void IOManager::showSending(RunMode mode) {
#if USE_DISPLAY
  if (!displayReady_) return;

  display_.clearDisplay();
  display_.setTextColor(SSD1306_WHITE);
  display_.setTextSize(1);
  display_.setCursor(0, 0);
  display_.printf("%s COMPLETE\n", modeName(mode));
  display_.println("Sending data...");
  display_.display();
#else
  (void)mode;
#endif
}

void IOManager::showPosition(float x, float y, float confidence, bool converged) {
#if USE_DISPLAY
  if (!displayReady_) return;

  display_.clearDisplay();
  display_.setTextColor(SSD1306_WHITE);
  display_.setTextSize(1);
  display_.setCursor(0, 0);

  display_.println("UWB Position");
  display_.printf("X:%8.1f cm\n", x);
  display_.printf("Y:%8.1f cm\n", y);
  display_.printf("Conf:%5.1f%% %s", confidence * 100.0f, converged ? "OK" : "LM");
  display_.display();
#else
  (void)x;
  (void)y;
  (void)confidence;
  (void)converged;
#endif
}

void IOManager::showBlockingError(const String& msg) {
  log(DebugLevel::Error, msg);

#if USE_DISPLAY
  if (!displayReady_) return;

  display_.clearDisplay();
  display_.setTextColor(SSD1306_WHITE);
  display_.setTextSize(1);
  display_.setCursor(0, 0);
  display_.println("BLOCKING ERROR");
  display_.println(msg);
  display_.display();
#endif
}
