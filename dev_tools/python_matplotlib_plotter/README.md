# Python + matplotlib Serial Plotter

This folder contains a simple serial plotter for ESP32 data.

## Files

- `serial_plotter.py`: Reads serial data and draws a live chart.
- `esp32_plot_demo.ino`: Example ESP32 sketch that prints plot-friendly data.
- `requirements.txt`: Python dependencies.

## Install

```bash
python3 -m pip install -r requirements.txt
```

## Run

```bash
python3 serial_plotter.py --port /dev/cu.usbserial-310 --baud 115200
```

## Supported serial formats

### Single value per line

```txt
123
124
125
```

### Multiple values per line

```txt
wave=12.3,ramp=45.0
wave=12.8,ramp=46.0
```

## Notes

- Your ESP32 sketch must print numeric data.
- The Serial Monitor and Python script must use the same baud rate.
- If the serial port is busy, close Arduino IDE Serial Monitor first.
