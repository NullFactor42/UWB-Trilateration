#!/usr/bin/env python3
"""Capture newline-delimited JSON forwarded by the UWB WebSocket bridge.

The ESP32-S3 receiver bridge forwards each WebSocket text frame to the PC as
one serial line. This script stores every received line in JSONL and extracts
raw distance/RSSI samples into one CSV file per anchor when those fields are
present.
"""

from __future__ import annotations

import argparse
import csv
import json
import re
import sys
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Iterable, Mapping


DISTANCE_ARRAY_KEYS = ("raw_dist", "distances", "distance_samples")
RSSI_ARRAY_KEYS = ("raw_rssi", "rssis", "rssi_samples")
DISTANCE_SCALAR_KEYS = ("distance_cm", "distance", "dist_cm", "dist")
RSSI_SCALAR_KEYS = ("rssi_dbm", "rssi")
ANCHOR_NAME_KEYS = ("name", "anchor_name", "anchor", "address")
ANCHOR_ID_KEYS = ("id", "anchor_id", "index")
SAMPLE_INDEX_KEYS = ("sample_index", "sample", "idx")
DEVICE_TIME_KEYS = ("time_ms", "timestamp_ms", "device_time_ms")

CSV_HEADER = [
    "pc_time_iso",
    "pc_time_unix_s",
    "packet_index",
    "device_time_ms",
    "message_type",
    "anchor_id",
    "anchor_name",
    "sample_index",
    "distance_cm",
    "rssi_dbm",
]


def first_value(mapping: Mapping[str, Any], keys: Iterable[str], default: Any = None) -> Any:
    for key in keys:
        if key in mapping:
            return mapping[key]
    return default


def to_list(value: Any) -> list[Any]:
    if value is None:
        return []
    if isinstance(value, list):
        return value
    if isinstance(value, tuple):
        return list(value)
    return [value]


def safe_filename(value: Any) -> str:
    text = str(value).strip() or "unknown_anchor"
    text = re.sub(r"[^A-Za-z0-9_.-]+", "_", text)
    return text.strip("._") or "unknown_anchor"


def utc_now() -> tuple[str, float]:
    unix_time = time.time()
    iso_time = datetime.fromtimestamp(unix_time, tz=timezone.utc).isoformat(timespec="milliseconds")
    return iso_time, unix_time


def extract_anchor_samples(message: Mapping[str, Any]) -> list[dict[str, Any]]:
    """Extract raw sample rows from known telemetry and raw-test JSON shapes."""
    message_type = str(message.get("type", "unknown"))
    device_time_ms = first_value(message, DEVICE_TIME_KEYS)
    samples: list[dict[str, Any]] = []

    anchors_value = message.get("anchors")
    if isinstance(anchors_value, list):
        for fallback_id, anchor_value in enumerate(anchors_value):
            if not isinstance(anchor_value, Mapping):
                continue

            anchor_id = first_value(anchor_value, ANCHOR_ID_KEYS, fallback_id)
            anchor_name = first_value(anchor_value, ANCHOR_NAME_KEYS, f"anchor_{anchor_id}")

            distances = to_list(first_value(anchor_value, DISTANCE_ARRAY_KEYS))
            rssis = to_list(first_value(anchor_value, RSSI_ARRAY_KEYS))

            if not distances:
                scalar_distance = first_value(anchor_value, DISTANCE_SCALAR_KEYS)
                distances = to_list(scalar_distance)
            if not rssis:
                scalar_rssi = first_value(anchor_value, RSSI_SCALAR_KEYS)
                rssis = to_list(scalar_rssi)

            sample_count = max(len(distances), len(rssis))
            if sample_count == 0:
                continue

            explicit_index = first_value(anchor_value, SAMPLE_INDEX_KEYS)
            for sample_offset in range(sample_count):
                sample_index = explicit_index if sample_count == 1 and explicit_index is not None else sample_offset
                samples.append(
                    {
                        "device_time_ms": device_time_ms,
                        "message_type": message_type,
                        "anchor_id": anchor_id,
                        "anchor_name": anchor_name,
                        "sample_index": sample_index,
                        "distance_cm": distances[sample_offset] if sample_offset < len(distances) else None,
                        "rssi_dbm": rssis[sample_offset] if sample_offset < len(rssis) else None,
                    }
                )

        return samples

    anchor_value = message.get("anchor")
    if isinstance(anchor_value, Mapping):
        merged: dict[str, Any] = dict(message)
        merged.update(anchor_value)
    else:
        merged = dict(message)

    distance = first_value(merged, DISTANCE_SCALAR_KEYS)
    rssi = first_value(merged, RSSI_SCALAR_KEYS)
    distance_array = to_list(first_value(merged, DISTANCE_ARRAY_KEYS))
    rssi_array = to_list(first_value(merged, RSSI_ARRAY_KEYS))

    if not distance_array and distance is not None:
        distance_array = [distance]
    if not rssi_array and rssi is not None:
        rssi_array = [rssi]

    sample_count = max(len(distance_array), len(rssi_array))
    if sample_count == 0:
        return samples

    anchor_id = first_value(merged, ANCHOR_ID_KEYS, "unknown")
    anchor_name = first_value(merged, ANCHOR_NAME_KEYS, f"anchor_{anchor_id}")
    explicit_index = first_value(merged, SAMPLE_INDEX_KEYS)

    for sample_offset in range(sample_count):
        sample_index = explicit_index if sample_count == 1 and explicit_index is not None else sample_offset
        samples.append(
            {
                "device_time_ms": device_time_ms,
                "message_type": message_type,
                "anchor_id": anchor_id,
                "anchor_name": anchor_name,
                "sample_index": sample_index,
                "distance_cm": distance_array[sample_offset] if sample_offset < len(distance_array) else None,
                "rssi_dbm": rssi_array[sample_offset] if sample_offset < len(rssi_array) else None,
            }
        )

    return samples


class AnchorCsvFiles:
    def __init__(self, output_dir: Path, session_name: str) -> None:
        self.output_dir = output_dir
        self.session_name = session_name
        self._files: dict[str, Any] = {}
        self._writers: dict[str, csv.DictWriter] = {}

    def write(self, row: dict[str, Any]) -> None:
        anchor_key = safe_filename(row.get("anchor_name", row.get("anchor_id", "unknown_anchor")))

        if anchor_key not in self._writers:
            path = self.output_dir / f"{self.session_name}__{anchor_key}.csv"
            file_object = path.open("w", newline="", encoding="utf-8")
            writer = csv.DictWriter(file_object, fieldnames=CSV_HEADER)
            writer.writeheader()
            self._files[anchor_key] = file_object
            self._writers[anchor_key] = writer

        self._writers[anchor_key].writerow(row)
        self._files[anchor_key].flush()

    def close(self) -> None:
        for file_object in self._files.values():
            file_object.close()
        self._files.clear()
        self._writers.clear()


class PySerialUnavailableError(RuntimeError):
    pass


def load_pyserial() -> tuple[Any, Any]:
    try:
        import serial  # type: ignore
        from serial.tools import list_ports  # type: ignore
    except ImportError as exc:
        raise PySerialUnavailableError(
            "pySerial is not installed in this Python environment. "
            "Run: python -m pip install pyserial"
        ) from exc

    if not hasattr(serial, "Serial"):
        module_path = getattr(serial, "__file__", "unknown")
        raise PySerialUnavailableError(
            "The imported 'serial' module is not pySerial. "
            "Uninstall the conflicting package with: python -m pip uninstall serial\n"
            "Then install pySerial with: python -m pip install --upgrade pyserial\n"
            f"Imported module path: {module_path}"
        )

    return serial, list_ports


def print_ports() -> int:
    try:
        _, list_ports = load_pyserial()
    except PySerialUnavailableError as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 2

    ports = list(list_ports.comports())
    if not ports:
        print("No serial ports found.")
        return 0

    for port in ports:
        print(f"{port.device}: {port.description} [{port.hwid}]")
    return 0


def capture_serial(args: argparse.Namespace) -> int:
    try:
        serial, _ = load_pyserial()
    except PySerialUnavailableError as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 2

    output_dir = Path(args.output_dir).expanduser().resolve()
    output_dir.mkdir(parents=True, exist_ok=True)

    default_name = datetime.now().strftime("uwb_%Y%m%d_%H%M%S")
    session_name = safe_filename(args.session_name or default_name)
    jsonl_path = output_dir / f"{session_name}.jsonl"

    packet_index = 0
    extracted_sample_count = 0
    start_monotonic = time.monotonic()
    anchor_files = AnchorCsvFiles(output_dir, session_name)

    print(f"Opening {args.port} at {args.baud} baud...")
    print(f"JSONL output: {jsonl_path}")
    print("Press Ctrl+C to stop.")

    try:
        with serial.Serial(
            port=args.port,
            baudrate=args.baud,
            timeout=args.timeout,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
        ) as device, jsonl_path.open("w", encoding="utf-8") as jsonl_file:
            while True:
                if args.duration is not None and time.monotonic() - start_monotonic >= args.duration:
                    break
                if args.max_packets is not None and packet_index >= args.max_packets:
                    break

                raw_line = device.readline()
                if not raw_line:
                    continue

                line = raw_line.decode("utf-8", errors="replace").strip()
                if not line:
                    continue

                packet_index += 1
                pc_time_iso, pc_time_unix_s = utc_now()

                if not args.quiet:
                    print(line)

                record: dict[str, Any] = {
                    "pc_time_iso": pc_time_iso,
                    "pc_time_unix_s": pc_time_unix_s,
                    "packet_index": packet_index,
                }

                try:
                    message = json.loads(line)
                    record["data"] = message
                except json.JSONDecodeError as exc:
                    message = None
                    record["raw_text"] = line
                    record["json_error"] = str(exc)

                jsonl_file.write(json.dumps(record, ensure_ascii=False, separators=(",", ":")) + "\n")
                jsonl_file.flush()

                if isinstance(message, Mapping):
                    for sample in extract_anchor_samples(message):
                        csv_row = {
                            "pc_time_iso": pc_time_iso,
                            "pc_time_unix_s": pc_time_unix_s,
                            "packet_index": packet_index,
                            **sample,
                        }
                        anchor_files.write(csv_row)
                        extracted_sample_count += 1

    except KeyboardInterrupt:
        print("\nCapture stopped by user.")
    except serial.SerialException as exc:
        print(f"Serial error: {exc}", file=sys.stderr)
        return 3
    finally:
        anchor_files.close()

    elapsed = time.monotonic() - start_monotonic
    print(f"Packets captured: {packet_index}")
    print(f"Raw samples extracted: {extracted_sample_count}")
    print(f"Elapsed time: {elapsed:.2f} s")
    print(f"Output directory: {output_dir}")
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Capture JSON lines forwarded by the ESP32-S3 UWB WebSocket bridge."
    )
    parser.add_argument("--port", help="Serial port, for example COM5 or /dev/ttyACM0")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baud rate (default: 115200)")
    parser.add_argument("--timeout", type=float, default=0.5, help="Serial read timeout in seconds")
    parser.add_argument("--output-dir", default="data", help="Output directory (default: data)")
    parser.add_argument("--session-name", help="Base name for the output files")
    parser.add_argument("--duration", type=float, help="Stop after this many seconds")
    parser.add_argument("--max-packets", type=int, help="Stop after this many serial lines")
    parser.add_argument("--quiet", action="store_true", help="Do not print every received line")
    parser.add_argument("--list-ports", action="store_true", help="List available serial ports and exit")
    return parser


def main() -> int:
    parser = build_parser()
    args = parser.parse_args()

    if args.list_ports:
        return print_ports()

    if not args.port:
        parser.error("--port is required unless --list-ports is used")

    if args.duration is not None and args.duration <= 0:
        parser.error("--duration must be greater than zero")

    if args.max_packets is not None and args.max_packets <= 0:
        parser.error("--max-packets must be greater than zero")

    return capture_serial(args)


if __name__ == "__main__":
    raise SystemExit(main())
