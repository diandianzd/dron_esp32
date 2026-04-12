from __future__ import annotations

import argparse
import time
from collections import deque
from typing import Dict

import matplotlib.pyplot as plt
import serial


def parse_line(line: str) -> Dict[str, float]:
    line = line.strip()
    if not line:
        return {}

    if "," not in line and "=" not in line:
        return {"value": float(line)}

    values: Dict[str, float] = {}
    for chunk in line.split(","):
        chunk = chunk.strip()
        if not chunk:
            continue
        if "=" in chunk:
            key, raw_value = chunk.split("=", 1)
            values[key.strip()] = float(raw_value.strip())
        else:
            values[f"value_{len(values) + 1}"] = float(chunk)
    return values


def main() -> None:
    parser = argparse.ArgumentParser(description="Live serial plotter for ESP32")
    parser.add_argument("--port", required=True, help="Serial port, for example /dev/cu.usbserial-310")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate")
    parser.add_argument("--max-points", type=int, default=200, help="Number of points to keep on screen")
    args = parser.parse_args()

    ser = serial.Serial(args.port, args.baud, timeout=1)
    time.sleep(2)

    plt.ion()
    fig, ax = plt.subplots()

    x_values = deque(maxlen=args.max_points)
    series: Dict[str, deque[float]] = {}
    lines = {}
    index = 0

    try:
        while True:
            raw = ser.readline().decode("utf-8", errors="ignore").strip()
            if not raw:
                continue

            try:
                parsed = parse_line(raw)
            except ValueError:
                continue

            if not parsed:
                continue

            x_values.append(index)
            index += 1

            for name in list(series.keys()):
                if name not in parsed:
                    series[name].append(series[name][-1] if series[name] else 0.0)

            for name, value in parsed.items():
                if name not in series:
                    series[name] = deque(maxlen=args.max_points)
                    lines[name], = ax.plot([], [], label=name)
                    ax.legend(loc="upper right")
                series[name].append(value)

            for name, data in series.items():
                if len(data) < len(x_values):
                    data.append(data[-1] if data else 0.0)
                lines[name].set_data(list(x_values), list(data))

            ax.relim()
            ax.autoscale_view()
            ax.set_xlabel("Sample")
            ax.set_ylabel("Value")
            ax.set_title("ESP32 Serial Plot")

            plt.pause(0.01)
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()
        plt.ioff()
        plt.show()


if __name__ == "__main__":
    main()
