# UWB-Trilateration

A modular indoor positioning system based on RYUW122 UWB ranging modules and Seeed Studio XIAO ESP32-S3 microcontrollers. The project implements range acquisition, multi-anchor management, robust nonlinear position estimation, telemetry and experimental data logging.

## System architecture

```mermaid
flowchart LR
    A[UWB anchors] <-->|UWB ranging| B[UWB module]
    B <-->|UART| C[XIAO ESP32-S3 tag]
    C -->|WebSocket / Wi-Fi| D[XIAO ESP32-S3 bridge]
    D -->|USB serial| E[Python data capture]
    E --> F[JSONL / CSV]
    C --> G[Position estimate / OLED]
```

### Features

- Multi-anchor UWB distance acquisition and statistical filtering.
- Semi-empirical distance calibration with near-field bias correction.
- Weighted nonlinear least squares using Levenberg–Marquardt, with residual-based robust weighting.
- Geometry-dependent damping and step limiting, GDOP, and estimator confidence metrics.
- Normal and test acquisition modes with configurable sample counts.
- Real-time JSON telemetry over WebSocket and serial capture to CSV/JSONL.

## Repository structure

```text
UWB_Trilateration/
├── UWB_Xiao-esp32s3/
│   ├── include/config/     # Hardware, acquisition, solver and network settings
│   ├── src/tag/            # UWB acquisition, processing, positioning and telemetry
│   ├── src/bridge/         # Wi-Fi AP, WebSocket server and serial forwarding
│   ├── platformio.ini      # PlatformIO build environments
│   └── WEIGHTING_MODEL.md   # Measurement and geometry models
└── Python/
    ├── uwb_serial_capture.py
    ├── requirements.txt
    └── README_python_bridge.md
```

## Hardware and software

- Seeed Studio XIAO ESP32-S3.
- RYUW122 UWB ranging modules configured as a tag and anchors.
- SSD1306 OLED display (optional via build configuration).
- PlatformIO with the Arduino framework.
- Python 3.10+ and pyserial.

## Firmware

Both ESP32-S3 roles are built from the same PlatformIO project:

```bash
cd UWB_Trilateration/UWB_Xiao-esp32s3
pio run -e tag
pio run -e bridge
```

Select the appropriate serial port when uploading:

```bash
pio run -e bridge -t upload --upload-port COM3
pio run -e tag -t upload --upload-port COM5
```

Replace the example serial ports with those assigned by the operating system. Configure matching Wi-Fi credentials in `include/config/NetworkConfig.h` and `src/bridge/main.cpp`. The included password is a placeholder; choose a new password before deployment.

### Configuration

| File | Purpose |
| --- | --- |
| `AnchorConfig.h` | Anchor identifiers, coordinates (cm), module-specific correction factors |
| `Config.h` | Normal / test mode selection |
| `modes/NormalModeConfig.h`, `modes/TestModeConfig.h` | Sampling and test anchor selection |
| `ProcessingConfig.h` | Distance calibration and measurement weighting |
| `SolverConfig.h` | LM parameters, robust weighting, geometry handling and vertical separation |
| `UWBConfig.h`, `internal/UWBInternalConfig.h` | Ranging and discovery timing |
| `HardwareConfig.h`, `BuildConfig.h` | Hardware pins and compile-time features |

The current default anchor configuration defines a 420 × 240 cm rectangle. Adjust anchor coordinates and vertical separation to match the physical installation before running the estimator.

## Position estimation

The estimator combines calibrated range measurements with a diagonal statistical weighting matrix. The base measurement weights account for effective variance and RSSI confidence. Robust residual reweighting is enabled after accepted LM steps. The geometry matrix is evaluated separately to adapt damping and step length without directly inserting geometry penalties into the measurement weights.

See [Distance Weighting and Geometry Handling](UWB_Trilateration/UWB_Xiao-esp32s3/WEIGHTING_MODEL.md) for the detailed mathematical model.

## Python acquisition

Power up the bridge, connect the tag and close any serial monitor using the bridge port.

```bash
cd UWB_Trilateration/Python
python -m pip install -r requirements.txt
python uwb_serial_capture.py --list-ports
python uwb_serial_capture.py --port COM3 --session-name example --output-dir measurements
```

The capture script stores telemetry in JSONL and per-anchor sample data in CSV. See the [Python bridge documentation](UWB_Trilateration/Python/README_python_bridge.md).

## Experimental data

The capture script saves measurement and telemetry files locally. Experimental datasets are not distributed with this repository. Keep generated data in the local output directories, outside version control.

## Project background

This project was developed as part of a professional engineering internship at LabSens DY, Pontificia Universidad Católica de Valparaíso (PUCV), Chile, under the supervision of Prof. Daniel Yunge.

The repository documents the implementation of a UWB-based positioning system, including embedded firmware, nonlinear position estimation, measurement processing and telemetry tools.

## Acknowledgements

- LabSens DY — Pontificia Universidad Católica de Valparaíso.
- Prof. Daniel Yunge — Project supervision.
- Project collaborators who contributed to the development and experimental validation of the system.

## License and intellectual property

This repository is publicly available with permission for publication.

No open-source license has been granted at this time. Public availability does not imply authorization to reproduce, modify, redistribute or commercially exploit the software beyond applicable legal rights.
