# Distance Weighting and Geometry Handling

## Processing pipeline

Each anchor follows the same sequence:

1. Reject raw-distance outliers using the initial mean and standard deviation.
2. Apply the shared semi-empirical distance correction to every accepted sample.
3. Calculate the corrected sample mean and sample variance.
4. Build an effective variance from:
   - measured sample variance,
   - the distance-dependent repeatability floor,
   - the physical-module repeatability scale,
   - correction-model uncertainty.
5. Compare the measured RSSI with the expected RSSI at the corrected distance.
6. Calculate the diagonal measurement weight.
7. Normalize the active weights so their mean is one.
8. During LM iterations, apply a delayed Huber factor to inconsistent residuals.

## Shared distance correction

The corrected distance is

```text
corrected = linearSlope * measured
          + linearIntercept
          + nearAmplitude * exp(-0.5 * ((measured - nearCenter) / nearWidth)^2)
```

The linear component is based on the assisted 1-12 m measurements. The Gaussian
component is restricted to the near-field region and compensates the additional
bias observed below approximately 1 m.

## Diagonal measurement weight

The unnormalized anchor weight is

```text
inverseVarianceWeight = rssiConfidence / effectiveVariance
```

where

```text
effectiveVariance = max(sampleVariance, modeledRepeatabilityVariance)
                  + correctionModelVariance
```

The active weights are normalized before LM:

```text
measurementWeight[i] = activeAnchorCount
                     * inverseVarianceWeight[i]
                     / sum(inverseVarianceWeight)
```

The diagonal weight matrix is therefore

```text
W = diag(effectiveWeight[0], ..., effectiveWeight[N - 1])
```

## Robust residual weighting

Robust weighting is enabled only after accepted LM updates. This prevents a poor
initial guess from reducing valid anchors. The standardized residual is

```text
normalizedResidual = abs(residual) / effectiveSigma
```

and the Huber confidence is

```text
robustConfidence = 1                                      if u <= threshold
robustConfidence = max(threshold / u, minimumConfidence)  otherwise
```

The final diagonal entry is

```text
effectiveWeight = measurementWeight * robustConfidence
```

followed by active-weight normalization.

## Geometry handling

Measurement weights do not include angular or collinearity factors. Pure geometry
is evaluated with the unweighted matrix

```text
G = transpose(J) * J
```

The geometry quality is

```text
geometryQuality = 2 * minimumEigenvalue(G) / trace(G)
```

This value approaches one for balanced geometry and zero for nearly collinear
geometry. Poor geometry increases LM damping and reduces the maximum accepted
step, but it does not modify individual anchor weights.

## Main configuration locations

- `include/config/ProcessingConfig.h`: correction, near-field, variance, and RSSI constants.
- `include/config/SolverConfig.h`: robust weighting and geometry stabilization constants.
- `include/config/AnchorConfig.h`: anchor coordinates and physical-module scales.
- `src/tag/AnchorProcessor.cpp`: correction and base weight calculation.
- `src/tag/PositionSolver.cpp`: robust weights, geometry quality, and LM damping.
