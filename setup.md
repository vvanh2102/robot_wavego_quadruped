# Arduino IDE Setup for WAVEGO Pro

The versions below are the set that built successfully with Arduino IDE 2.

## 1. ESP32 board package

1. In **File → Preferences → Additional boards manager URLs**, add:
   ```
   https://espressif.github.io/arduino-esp32/package_esp32_index.json
   ```
2. In **Boards Manager**, install **esp32 by Espressif Systems**, version **2.0.17**.

The project has not been tried with core 3.x, so stay on 2.0.17.

## 2. Libraries (Library Manager)

| Name in Library Manager | Version | Author | Used for |
|---|---|---|---|
| SCServo | **1.0.2** | FT&WS | The 12 bus servos |
| ArduinoJson | **7.4.2** | Benoit Blanchon | JSON commands and feedback |
| Adafruit GFX Library | **2.0.1** | Adafruit | Text drawing on the OLED |
| Adafruit SSD1306 | **2.5.13** | Adafruit | OLED display |
| Adafruit BusIO | **1.17.4** | Adafruit | Dependency of GFX |
| Adafruit NeoPixel | **1.12.5** | Adafruit | RGB LEDs |
| ICM20948_WE | **1.2.5** | Wolfgang Ewald | IMU |
| INA219_WE | **1.3.8** | Wolfgang Ewald | Battery measurement |
| SimpleKalmanFilter | **0.1.0** | Denys Sene | IMU noise filtering |

To pick an exact version: search for the library name, choose the number in the drop-down list, then click **Install**. If the IDE asks to install dependencies, choose **Install all**.

`WiFi`, `WebServer`, `Wire`, `LittleFS` and ESP-NOW come with the ESP32 core; there is nothing extra to install.

## 3. Open and upload the code

1. Open `src/src.ino`. This file is empty on purpose; the main code is in `src/main.cpp`.
2. In the **Tools** menu, select:

| Setting | Value |
|---|---|
| Board | ESP32 Dev Module |
| Upload Speed | 921600 |
| Flash Size | 4MB |
| Partition Scheme | Default |
| PSRAM | Disabled |
| Erase All Flash Before Sketch Upload | **Disabled** |

3. Select the correct port (for example `/dev/ttyUSB0`) and click **Upload**.
4. Open the Serial Monitor at **115200** baud.

> **Warning:** enabling *Erase All Flash* deletes the `boot.mission` file, which holds the joint calibration values (if you saved them there).
