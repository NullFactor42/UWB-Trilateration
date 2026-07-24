# UWB XIAO ESP32-S3 firmware

The TAG controller and the receiver bridge share one PlatformIO project.

## Environments

- `tag`: UWB acquisition, processing, display, and WebSocket client.
- `bridge`: Wi-Fi access point, WebSocket server, and Serial forwarding.

## Commands

```bash
pio run -e tag
pio run -e tag -t upload
pio device monitor -e tag

pio run -e bridge
pio run -e bridge -t upload
pio device monitor -e bridge
```

The current upload and monitor ports are configured independently in `platformio.ini`.
