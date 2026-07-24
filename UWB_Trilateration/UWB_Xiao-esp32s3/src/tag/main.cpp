#include <Arduino.h>
#include "config/Config.h"
#include "config/HardwareConfig.h"
#include "config/SolverConfig.h"
#include "config/SystemLimits.h"
#include "config/UWBConfig.h"
#include "config/internal/UWBInternalConfig.h"
#include "config/UserInterfaceConfig.h"
#include "config/modes/NormalModeConfig.h"
#include "config/modes/TestModeConfig.h"
#include "Types.h"
#include "IOManager.h"
#include "UWBManager.h"
#include "AnchorProcessor.h"
#include "PositionSolver.h"
#include "WifiLink.h"

IOManager io;
UWBManager uwb(io);
AnchorProcessor anchorProcessor(io);
PositionSolver solver(io);
WifiLink wifiLink(io);

SystemState state;

AnchorRawData rawAnchors[SystemLimits::MAX_ANCHORS];
AnchorProcessedData processedAnchors[SystemLimits::MAX_ANCHORS];
PositionResult lastPosition;

enum class CyclePhase : uint8_t {
  Idle = 0,
  Acquiring
};

CyclePhase cyclePhase = CyclePhase::Idle;

bool readyScreenActive = false;
bool buttonPressed = false;
bool buttonTriggered = false;
uint32_t buttonPressedAtMs = 0;
bool lastDisplayedWifiState = false;
bool lastDisplayedWebSocketState = false;
bool anchorScanDisplayActive = false;
uint32_t lastAnchorScanCompletedMs = 0;

static const char* runModeName(RunMode mode) {
  switch (mode) {
    case RunMode::Normal: return "NORMAL";
    case RunMode::Test: return "TEST";
    default: return "UNKNOWN";
  }
}

static uint16_t activeModeSampleCount() {
  switch (AppConfig::RUN_MODE) {
    case RunMode::Normal:
      return NormalModeConfig::SAMPLE_COUNT;
    case RunMode::Test:
      return TestModeConfig::SAMPLE_COUNT;
    default:
      return 0;
  }
}

static void configureAnchorsForMode() {
  state.configuredAnchorCount = 0;

  for (uint8_t i = 0; i < SystemLimits::MAX_ANCHORS; i++) {
    const bool enabled = AppConfig::RUN_MODE == RunMode::Test
      ? TestModeConfig::ENABLED_ANCHORS[i]
      : true;

    state.configuredAnchors[i] = enabled;
    state.detectedAnchors[i] = false;
    if (enabled) state.configuredAnchorCount++;
  }
}

static bool waitForTagConnection() {
  while (true) {
    io.showSetupStage("Fetching tag...");

    if (uwb.pingTag()) {
      io.showSetupStage("Tag detected", "Continuing setup...");
      delay(UserInterfaceConfig::SETUP_STAGE_HOLD_MS);
      return true;
    }

    io.log(
      DebugLevel::Warn,
      "UWB TAG not detected; clearing UART before the next ping"
    );
    io.showSetupStage("Tag not detected", "Retrying...");

    uwb.clearSerial();
    delay(UWBInternalConfig::TAG_RETRY_DELAY_MS);
  }
}

static void useConfiguredAnchorsAsCandidates() {
  state.detectedAnchorCount = 0;

  for (uint8_t i = 0; i < SystemLimits::MAX_ANCHORS; i++) {
    state.detectedAnchors[i] = state.configuredAnchors[i];
    if (state.detectedAnchors[i]) state.detectedAnchorCount++;
  }
}

static void runInitialAnchorScan() {
  state.detectedAnchorCount = 0;

  if (AppConfig::RUN_MODE == RunMode::Test) {
    useConfiguredAnchorsAsCandidates();
    return;
  }

  if (!NormalModeConfig::ENABLE_ANCHOR_DISCOVERY) {
    useConfiguredAnchorsAsCandidates();
    io.log(
      DebugLevel::Info,
      "Anchor discovery disabled; configured anchors are used as candidates"
    );
    return;
  }

  io.showSetupStage("Detecting anchors", "Please wait...");

  if (!uwb.startAnchorScan(state.configuredAnchors)) {
    useConfiguredAnchorsAsCandidates();
    io.log(
      DebugLevel::Warn,
      "Anchor discovery could not start; configured anchors are used as candidates"
    );
    return;
  }

  while (
    !uwb.updateAnchorScan(
      state.detectedAnchors,
      state.detectedAnchorCount
    )
  ) {
    delay(1);
  }

  lastAnchorScanCompletedMs = millis();

  io.logf(
    DebugLevel::Info,
    "Anchor discovery complete: %u/%u detected",
    state.detectedAnchorCount,
    state.configuredAnchorCount
  );

  io.showSetupStage(
    "Anchor scan complete",
    String(state.detectedAnchorCount) + "/" +
      String(state.configuredAnchorCount) + " detected"
  );
  delay(UserInterfaceConfig::SETUP_STAGE_HOLD_MS);
}

static void updateLinkStateCache() {
  lastDisplayedWifiState = wifiLink.isWifiReady();
  lastDisplayedWebSocketState = wifiLink.isWebSocketReady();
  state.wifiReady = lastDisplayedWifiState;
  state.websocketReady = lastDisplayedWebSocketState;
}

static bool enoughNormalAnchorsConfigured();

static void showReadyStatus() {
  readyScreenActive = true;

  const uint8_t displayedAnchorCount = AppConfig::RUN_MODE == RunMode::Test
    ? state.configuredAnchorCount
    : state.detectedAnchorCount;

  const bool canStart =
    AppConfig::RUN_MODE == RunMode::Test
      ? state.configuredAnchorCount > 0
      : enoughNormalAnchorsConfigured();

  io.showReady(
    AppConfig::RUN_MODE,
    displayedAnchorCount,
    state.configuredAnchorCount,
    activeModeSampleCount(),
    state.uwbReady,
    wifiLink.isWifiReady(),
    wifiLink.isWebSocketReady(),
    canStart
  );

  updateLinkStateCache();
}

static void refreshIdleDisplayForLinkChanges() {
  if (uwb.isAnchorScanActive()) return;

  const bool wifiReady = wifiLink.isWifiReady();
  const bool websocketReady = wifiLink.isWebSocketReady();

  if (
    wifiReady == lastDisplayedWifiState &&
    websocketReady == lastDisplayedWebSocketState
  ) {
    return;
  }

  state.wifiReady = wifiReady;
  state.websocketReady = websocketReady;

  if (readyScreenActive) {
    showReadyStatus();
    return;
  }

  lastDisplayedWifiState = wifiReady;
  lastDisplayedWebSocketState = websocketReady;
}

static void startPeriodicAnchorScan() {
  if (AppConfig::RUN_MODE != RunMode::Normal) return;
  if (!NormalModeConfig::ENABLE_ANCHOR_DISCOVERY) return;
  if (!state.uwbReady) return;
  if (uwb.isAnchorScanActive()) return;

  anchorScanDisplayActive = readyScreenActive;

  if (anchorScanDisplayActive) {
    io.showSetupStage("Detecting anchors", "Please wait...");
  }

  if (!uwb.startAnchorScan(state.configuredAnchors)) {
    anchorScanDisplayActive = false;
  }
}

static bool servicePeriodicAnchorScan() {
  if (!uwb.isAnchorScanActive()) return false;

  if (
    !uwb.updateAnchorScan(
      state.detectedAnchors,
      state.detectedAnchorCount
    )
  ) {
    return false;
  }

  lastAnchorScanCompletedMs = millis();

  io.logf(
    DebugLevel::Info,
    "Anchor discovery complete: %u/%u detected",
    state.detectedAnchorCount,
    state.configuredAnchorCount
  );

  if (anchorScanDisplayActive) {
    showReadyStatus();
  }

  anchorScanDisplayActive = false;
  return true;
}

static void schedulePeriodicAnchorScan() {
  if (AppConfig::RUN_MODE != RunMode::Normal) return;
  if (!NormalModeConfig::ENABLE_ANCHOR_DISCOVERY) return;
  if (uwb.isAnchorScanActive()) return;

  if (
    millis() - lastAnchorScanCompletedMs >=
    NormalModeConfig::ANCHOR_SCAN_INTERVAL_MS
  ) {
    startPeriodicAnchorScan();
  }
}

static void blinkBeforeMeasure() {
  bool ledState = LOW;

  for (uint8_t i = 0; i < UserInterfaceConfig::PRE_MEASURE_BLINKS; i++) {
    ledState = !ledState;
    digitalWrite(HardwareConfig::LED_PIN, ledState);
    delay(UserInterfaceConfig::PRE_MEASURE_BLINK_MS);
    wifiLink.loop();
  }

  digitalWrite(HardwareConfig::LED_PIN, LOW);
}

static void reportBlockingError(const String& code, const String& message) {
  readyScreenActive = false;
  io.showBlockingError(message);
  wifiLink.sendBlockingError(code, message);
}

static bool enoughNormalAnchorsConfigured() {
  uint8_t count = 0;

  for (uint8_t i = 0; i < SystemLimits::MAX_ANCHORS; i++) {
    if (state.configuredAnchors[i] && state.detectedAnchors[i]) count++;
  }

  return count >= NormalModeConfig::MIN_ANCHORS;
}

static void finishNormalCycle() {
  cyclePhase = CyclePhase::Idle;
  readyScreenActive = false;

  if (!uwb.acquisitionHasSamples()) {
    PositionResult emptyResult;
    emptyResult.status = SystemStatus::NoSamples;
    lastPosition = emptyResult;

    reportBlockingError("no_samples", "No UWB samples received");
    wifiLink.sendNormalTelemetry(
      rawAnchors,
      processedAnchors,
      lastPosition,
      state.uwbReady
    );
    return;
  }

  // Acquisition does not modify the cached anchor list. Processing determines
  // how many anchors produced usable data during this cycle.
  const uint8_t active = anchorProcessor.process(
    state.detectedAnchors,
    rawAnchors,
    processedAnchors
  );

  if (active < NormalModeConfig::MIN_ANCHORS) {
    PositionResult invalidResult;
    invalidResult.status = SystemStatus::NotEnoughAnchors;
    invalidResult.activeAnchors = active;
    lastPosition = invalidResult;

    reportBlockingError("not_enough_anchors", "Processed anchors < 2");
    wifiLink.sendNormalTelemetry(
      rawAnchors,
      processedAnchors,
      lastPosition,
      state.uwbReady
    );
    return;
  }

  lastPosition = solver.solve(
    processedAnchors,
    SolverConfig::DEFAULT_Z_OFFSET_CM
  );

  if (lastPosition.status == SystemStatus::LmNotConverged) {
    io.log(DebugLevel::Warn, "LM did not converge; position is still reported");
  } else if (lastPosition.status == SystemStatus::SingularGeometry) {
    io.log(
      DebugLevel::Warn,
      "Singular geometry; position is still reported with low confidence"
    );
  }

  io.logf(
    DebugLevel::Info,
    "Position X=%.2fcm Y=%.2fcm confidence=%.1f%% converged=%s requests=%lu",
    lastPosition.x,
    lastPosition.y,
    lastPosition.confidence * 100.0f,
    lastPosition.converged ? "true" : "false",
    static_cast<unsigned long>(uwb.acquisitionRequestsSent())
  );

  io.showPosition(
    lastPosition.x,
    lastPosition.y,
    lastPosition.confidence,
    lastPosition.converged
  );

  wifiLink.sendNormalTelemetry(
    rawAnchors,
    processedAnchors,
    lastPosition,
    state.uwbReady
  );
}

static void finishTestCycle() {
  cyclePhase = CyclePhase::Idle;
  readyScreenActive = false;

  io.showSending(RunMode::Test);

  uint8_t respondingAnchors = 0;
  uint32_t totalSamplesReceived = 0;

  for (uint8_t i = 0; i < SystemLimits::MAX_ANCHORS; i++) {
    if (!state.configuredAnchors[i]) continue;

    if (rawAnchors[i].sampleCount > 0) {
      respondingAnchors++;
      totalSamplesReceived += rawAnchors[i].sampleCount;
    }

    wifiLink.sendTestAnchorData(
      i,
      rawAnchors[i],
      TestModeConfig::SAMPLE_COUNT
    );
    wifiLink.loop();
  }

  io.logf(
    DebugLevel::Info,
    "Test complete: anchors=%u/%u samples=%lu requests=%lu",
    respondingAnchors,
    state.configuredAnchorCount,
    static_cast<unsigned long>(totalSamplesReceived),
    static_cast<unsigned long>(uwb.acquisitionRequestsSent())
  );

  if (totalSamplesReceived == 0) {
    reportBlockingError("no_test_anchor_data", "No test anchor data received");
    return;
  }

  showReadyStatus();
}

static void startNormalCycle() {
  if (!state.uwbReady) {
    reportBlockingError("uwb_not_detected", "UWB TAG not detected");
    return;
  }

  if (!enoughNormalAnchorsConfigured()) {
    io.log(DebugLevel::Warn, "Not enough anchors detected");
    showReadyStatus();
    return;
  }

  blinkBeforeMeasure();
  io.showAcquisition(RunMode::Normal);
  readyScreenActive = false;

  uwb.startAcquisition(
    state.detectedAnchors,
    rawAnchors,
    NormalModeConfig::SAMPLE_COUNT
  );

  if (!uwb.isAcquiring()) {
    reportBlockingError("no_anchors_enabled", "No anchors enabled for acquisition");
    return;
  }

  cyclePhase = CyclePhase::Acquiring;
}

static void startTestCycle() {
  if (!state.uwbReady) {
    reportBlockingError("uwb_not_detected", "UWB TAG not detected");
    return;
  }

  if (state.configuredAnchorCount == 0) {
    reportBlockingError("no_anchors_enabled", "No test anchors enabled");
    return;
  }

  if (!io.isSerialReady() && !wifiLink.isWebSocketReady()) {
    reportBlockingError("no_test_output", "No test data output available");
    return;
  }

  blinkBeforeMeasure();
  io.showAcquisition(RunMode::Test);
  readyScreenActive = false;

  uwb.startAcquisition(
    state.configuredAnchors,
    rawAnchors,
    TestModeConfig::SAMPLE_COUNT
  );

  if (!uwb.isAcquiring()) {
    reportBlockingError("no_anchors_enabled", "No test anchors enabled");
    return;
  }

  cyclePhase = CyclePhase::Acquiring;
}

static void startSelectedMode() {
  switch (AppConfig::RUN_MODE) {
    case RunMode::Normal:
      startNormalCycle();
      break;

    case RunMode::Test:
      startTestCycle();
      break;

  }
}

static bool serviceAcquisitionCycle() {
  if (cyclePhase != CyclePhase::Acquiring) return false;

  // During acquisition, only the UWB UART is serviced. No display, Serial,
  // WebSocket, or TCP work is performed inside this timing-sensitive window.
  if (!uwb.updateAcquisition()) return false;

  cyclePhase = CyclePhase::Idle;

  // Network service resumes only after the UWB acquisition window has ended.
  wifiLink.loop();

  if (AppConfig::RUN_MODE == RunMode::Normal) {
    finishNormalCycle();
  } else if (AppConfig::RUN_MODE == RunMode::Test) {
    finishTestCycle();
  }

  return true;
}

static void handleButton() {
  const bool isPressed = digitalRead(HardwareConfig::BUTTON_PIN) == LOW;

  if (!isPressed) {
    buttonPressed = false;
    buttonTriggered = false;
    return;
  }

  if (!buttonPressed) {
    buttonPressed = true;
    buttonPressedAtMs = millis();
  }

  if (uwb.isAnchorScanActive()) return;

  if (
    !buttonTriggered &&
    millis() - buttonPressedAtMs >= UserInterfaceConfig::BUTTON_HOLD_TIME_MS
  ) {
    buttonTriggered = true;
    startSelectedMode();
  }
}

void setup() {
  delay(100);

  io.begin();
  io.showBoot("UWB Positioning", "Booting...");

  state.serialReady = io.isSerialReady();
  state.displayReady = io.isDisplayReady();

  pinMode(HardwareConfig::BUTTON_PIN, INPUT_PULLUP);
  pinMode(HardwareConfig::LED_PIN, OUTPUT);
  digitalWrite(HardwareConfig::LED_PIN, LOW);

  configureAnchorsForMode();

  // The local RYUW122 TAG is mandatory. Setup remains here until the module
  // answers an AT ping. After a failed ping, the UART input is cleared and the
  // next attempt is made after the configured retry delay.
  uwb.begin();
  state.uwbReady = waitForTagConnection();

  runInitialAnchorScan();

  io.showSetupStage("Connecting", "WebSocket...");
  wifiLink.begin();
  updateLinkStateCache();

  if (wifiLink.isWifiReady()) {
    io.showSetupStage("WebSocket starting", "Waiting for link...");
  } else {
    io.showSetupStage("WebSocket unavailable", "Serial remains active");
  }
  delay(UserInterfaceConfig::SETUP_STAGE_HOLD_MS);

  io.log(DebugLevel::Info, "Finalizing setup...");
  io.logf(DebugLevel::Info, "Mode: %s", runModeName(AppConfig::RUN_MODE));
  io.logf(DebugLevel::Info, "UWB TAG: %s", state.uwbReady ? "OK" : "ERROR");
  io.logf(
    DebugLevel::Info,
    "Anchors configured/detected: %u/%u",
    state.configuredAnchorCount,
    state.detectedAnchorCount
  );
  io.logf(
    DebugLevel::Info,
    "Display: %s",
    io.isDisplayReady() ? "OK" : "not available"
  );
  io.logf(
    DebugLevel::Info,
    "WiFi: %s",
    wifiLink.isWifiReady() ? "OK" : "not available"
  );
  io.logf(
    DebugLevel::Info,
    "WebSocket: %s",
    wifiLink.isWebSocketReady() ? "OK" : "not connected"
  );
  io.logf(
    DebugLevel::Info,
    "UWB request interval: %lu ms",
    static_cast<unsigned long>(UWBConfig::REQUEST_INTERVAL_MS)
  );

  if (
    AppConfig::RUN_MODE == RunMode::Test &&
    state.configuredAnchorCount == 0
  ) {
    reportBlockingError("no_anchors_enabled", "No test anchors enabled");
  } else {
    showReadyStatus();
  }

  io.log(DebugLevel::Info, "Setup complete");
}

void loop() {
  if (cyclePhase == CyclePhase::Acquiring) {
    serviceAcquisitionCycle();
    return;
  }

  wifiLink.loop();

  if (uwb.isAnchorScanActive()) {
    servicePeriodicAnchorScan();
  } else {
    schedulePeriodicAnchorScan();
  }

  refreshIdleDisplayForLinkChanges();
  handleButton();
}
