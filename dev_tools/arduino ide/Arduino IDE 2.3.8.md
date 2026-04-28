# Arduino IDE 2.3.8

## ESP32 Setup

1. Open Arduino IDE.
2. Click `File` > `New`.
3. Click `Arduino IDE` > `Preferences`.
4. Add this to `Additional boards manager URLs`:

   ```txt
   https://dl.espressif.com/dl/package_esp32_index.json
   ```

5. Click `OK`.
6. Click `Tools` > `Board` > `Boards Manager`.
7. Search for `ESP32`.
8. Install `esp32 by Espressif Systems`.
9. Click `Tools` > `Board` and select `ESP32 Dev Module`.
10. Connect the board.
11. Click `Tools` > `Port` and select the serial port.
12. Click `Tools` > `Upload Speed` and select `115200`.

## Example Code

```cpp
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

1. Click `Upload`.
2. If it stops at `Connecting...`, hold `BOOT`.
3. After upload, the program starts automatically.

## Serial Monitor

1. Click `Tools` > `Serial Monitor`.
2. Set baud rate to `115200`.

## Common Issues

- No serial port: try another data cable.
- Upload failed: check `Board` and `Port`.
- Garbled serial output: make sure Serial Monitor is also `115200`.
- Short garbled text on restart: usually normal ESP32 boot log.


