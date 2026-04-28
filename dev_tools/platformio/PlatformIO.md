# PlatformIO

## ESP32 Setup

1. Open VS Code.
2. Install the `PlatformIO IDE` extension.
3. Click the PlatformIO icon in the sidebar.
4. Click `New Project`.
5. Set `Name` to a project name such as `esp32_blink`.
6. Set `Board` to `Espressif ESP32 Dev Module`.
7. Set `Framework` to `Arduino`.
8. Click `Finish`.
9. Connect the ESP32 board with a data USB cable.
10. Open `platformio.ini` and confirm the board setting is:

   ```ini
   [env:esp32dev]
   platform = espressif32
   board = esp32dev
   framework = arduino
   monitor_speed = 115200
   ```

## Example Code

Replace `src/main.cpp` with:

```cpp
#include <Arduino.h>

void setup() {
  pinMode(2, OUTPUT);
}

void loop() {
  digitalWrite(2, HIGH);
  delay(1000);
  digitalWrite(2, LOW);
  delay(1000);
}
```

## Upload

1. Click the check mark to build.
2. Click the right arrow to upload.
3. If it stops at `Connecting...`, hold `BOOT`.
4. After upload, the program starts automatically.

## Serial Monitor

1. Click the plug icon in the PlatformIO status bar.
2. Set baud rate to `115200` if needed.

## Common Issues

- No serial port: try another data cable.
- Upload failed: check `board`, USB cable, and serial port.
- Build failed: make sure the correct ESP32 board is selected.
- Garbled serial output: make sure monitor speed is also `115200`.
- Short garbled text on restart: usually normal ESP32 boot log.
