#pragma once

#include <Arduino.h>

namespace SolverConfig {

constexpr uint8_t MAX_ITERATIONS = 40;
constexpr float TOLERANCE = 1e-4f;
constexpr float INITIAL_LAMBDA = 1e-2f;
constexpr float LAMBDA_UP_FACTOR = 2.0f;
constexpr float LAMBDA_DOWN_FACTOR = 0.30f;

// Robust residual weighting starts only after accepted LM updates so a distant
// initial guess does not incorrectly suppress valid anchors.
constexpr uint8_t ROBUST_START_ACCEPTED_STEPS = 2;
constexpr float HUBER_THRESHOLD_SIGMA = 2.5f;
constexpr float MIN_ROBUST_CONFIDENCE = 0.15f;

// Collinearity affects LM damping and step size, but it is not inserted into
// the diagonal measurement-weight matrix.
constexpr float GEOMETRY_EPSILON = 1e-6f;
constexpr float GEOMETRY_DAMPING_GAIN = 8.0f;
constexpr float MAX_GEOMETRY_DAMPING_SCALE = 50.0f;
constexpr float MAX_STEP_CM = 500.0f;
constexpr float MIN_STEP_SCALE = 0.001f;
constexpr float SINGULAR_GEOMETRY_QUALITY = 1e-5f;

// Approximate vertical separation between the TAG and the anchor plane.
constexpr float DEFAULT_Z_OFFSET_CM = 77.3f;

}  // namespace SolverConfig
