# Rolling Shutter Characterization

ESP32 firmware and hardware setup for characterizing rolling-shutter timing and removing the rolling-shutter effect.

This hardware is used by the companion [Rolling Shutter Correction](https://github.com/LBlokshtein/RollingShutterCorrection) project.

| Hardware setup | Camera, IMU, and LED detail |
| --- | --- |
| ![Annotated hardware setup](docs/assets/hardware-setup.png) | ![Annotated camera and IMU, showing that only LED D1 is connected](docs/assets/hardware-details.png) |

## Operating modes

The firmware has two operating modes selected by a switch.

The project provides shutter-time mode for measuring how long the camera takes to capture a frame and six-axis mode for recording ICM-20602 inertial-measurement data and sending it to a PC for rolling-shutter correction.

- **Switch open: shutter-time mode.** Toggles the DM41A08 LED every 2 ms and sends binary LED timing packets. Position the test screen so that the blinking LED illuminates it, then capture the screen with the camera. The known LED timing can be combined with the camera's known row count to determine the time required to capture the entire image.
- **Switch closed: six-axis mode.** Reads the ICM-20602 over SPI and sends binary six-axis IMU packets. Move the test screen out of the camera's view so that it captures real-world images while the six-axis data is recorded.

## Hardware

The current setup uses:

- ESP32-WROOM-32D
- DM41A08 LED bar
- ICM-20602 6-axis IMU breakout, wired over SPI
- Two-position switch or jumper
- A camera module with a rolling shutter
- An M12 F=12 lens in the shown setup

### Wiring
![ESP32 wiring diagram](docs/assets/wiring.png)

### Pinout

| Component | Signal | ESP32 pin |
| --- | --- | --- |
| ICM-20602 | VCC | 3V3 |
| ICM-20602 | GND | GND |
| ICM-20602 | SCK/SPC | GPIO18 |
| ICM-20602 | SDI/MOSI | GPIO23 |
| ICM-20602 | SDO/MISO | GPIO19 |
| ICM-20602 | CS | GPIO5 |
| DM41A08 | COM | GND |
| DM41A08 | D1 | GPIO13 |
| Switch | Pin 1 | GPIO12 |
| Switch | Pin 2 | GND |

Use a shared ground between the ESP32, IMU, LED, and camera setup. Keep the ICM-20602 powered within the breakout board's rated voltage range.

## Serial Packet Format

Both modes use the same packet framing with little-endian 16-bit and 32-bit fields.

| Field | Size | Description |
| --- | --- | --- |
| Sync | 2 bytes | `A5 5A` |
| Version | 1 byte | `02` |
| Mode | 1 byte | LED `01` or IMU `02` |
| Sequence | 2 bytes | Packet sequence number |
| Timestamp | 4 bytes | ESP32 `micros()` value |
| Payload length | 1 byte | LED `02` or IMU `0E` |
| Payload | Variable | Mode-specific data |
| CRC | 2 bytes | CRC-16-CCITT-FALSE over bytes from version through payload |

### LED payload

```text
blink_period_ms: uint16, little-endian
```

The LED toggle delay is 2 ms, so the encoded LED period is 4 ms. The toggle delay can be changed easily in `i_LED_delay`; a 2 ms delay is suitable for a typical 30 FPS camera.

### IMU payload

```text
accel_x: int16, little-endian
accel_y: int16, little-endian
accel_z: int16, little-endian
gyro_x:  int16, little-endian
gyro_y:  int16, little-endian
gyro_z:  int16, little-endian
accel_config: uint8
gyro_config:  uint8
```

The accelerometer and gyroscope fields are raw register values. Apply the full-scale range from `accel_config` and `gyro_config` in the receiving application. The firmware currently reads at ±2 g and ±250 dps.

## Build and Flash

The project uses PlatformIO with the Arduino framework.

1. Install [Visual Studio Code](https://code.visualstudio.com/) and the PlatformIO IDE extension.
2. Open this folder in VS Code.
3. Connect the ESP32 by USB.
4. Select the `esp32dev` environment.
5. Run `PlatformIO: Upload`.
6. Open the serial monitor at `115200` baud.

CLI build and upload commands:

```powershell
pio run
pio run --target upload
pio device monitor --baud 115200
```

For serial data capture, leave `b_DebugTextMode` set to `false`.

## Using the Characterization Setup

1. Connect all components according to the wiring diagram and verify that grounds are shared.
2. Upload the firmware and confirm the startup output from the serial monitor.
3. Set the switch to LED mode for blinking-target capture.
4. Capture the camera output while moving or changing the setup as required by the experiment.
5. Set the switch to IMU mode to collect timestamped motion data.
6. Time-align captured camera frames with the LED packet timestamps or IMU samples.

The exact experimental protocol will depend on the camera, frame rate, lighting, and rolling-shutter artifact being measured.

## License

This project is licensed under the [MIT License](LICENSE).

