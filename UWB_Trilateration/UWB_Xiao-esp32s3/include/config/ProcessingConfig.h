#pragma once

namespace ProcessingConfig {

constexpr float MIN_VARIANCE_CM2 = 1.0f;
constexpr float OUTLIER_SIGMA = 2.0f;

// Shared semi-empirical distance correction model. The linear component was
// fitted with the assisted 1-12 m test. The Gaussian component compensates
// the additional near-field bias observed between 30 and 90 cm.
constexpr float CORRECTION_LINEAR_SLOPE = 0.9940419351f;
constexpr float CORRECTION_LINEAR_INTERCEPT_CM = 3.5675713213f;
constexpr float CORRECTION_NEAR_AMPLITUDE_CM = 4.33639246f;
constexpr float CORRECTION_NEAR_CENTER_CM = 77.5065982f;
constexpr float CORRECTION_NEAR_WIDTH_CM = 39.6421f;

// Near-field activation is fully enabled through 90 cm and smoothly fades to
// zero at 100 cm so the long-range model dominates from 1 m onward.
constexpr float NEAR_FIELD_FULL_CM = 90.0f;
constexpr float NEAR_FIELD_END_CM = 100.0f;

// Empirical standard deviations used as lower bounds for the current sample
// variance. Values include repeatability only; correction-model uncertainty is
// added separately.
constexpr float LONG_RANGE_REPEATABILITY_STD_CM = 2.80f;
constexpr float NEAR_RANGE_REPEATABILITY_STD_CM = 3.85f;
constexpr float LONG_RANGE_MODEL_STD_CM = 2.83f;
constexpr float NEAR_RANGE_MODEL_STD_CM = 1.94f;

// Mean RSSI model obtained from the assisted 1-12 m measurements:
// RSSI = intercept + slope * log10(distance_m).
constexpr float RSSI_MODEL_INTERCEPT_DBM = -64.84355f;
constexpr float RSSI_MODEL_SLOPE_DB_PER_DECADE = -16.250337f;
constexpr float RSSI_DEADBAND_DB = 3.0f;
constexpr float MIN_RSSI_CONFIDENCE = 0.20f;

}  // namespace ProcessingConfig
