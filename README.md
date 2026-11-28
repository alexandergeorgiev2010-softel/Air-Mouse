# Air Mouse

A wireless motion-controlled mouse built with an ESP32 and MPU6050 sensor, using Bluetooth Low Energy (BLE) to control the computer cursor through hand movements.

## Features

- **Motion Control:** Control the mouse cursor using hand movements.
- **Wireless Connection:** Communicates with the computer through Bluetooth Low Energy (BLE).
- **Sensor Calibration:** Calibrates the MPU6050 to establish a reference position.
- **Motion Processing:** Uses sensor measurements to interpret hand movements.
- **Persistent Settings:** Saves calibration and configuration data using ESP32 Preferences.

## Hardware

- ESP32
- MPU6050 (accelerometer and gyroscope)
- USB cable for programming and power

## Software

- Arduino IDE
- ESP32 Arduino Core
- Wire library
- BleMouse library
- Preferences library

## How It Works

The MPU6050 measures acceleration and angular velocity along three axes. The ESP32 processes these measurements to determine the intended cursor movement and sends mouse commands to the computer over Bluetooth.

## Setup

1. Connect the MPU6050 to the ESP32 using I2C.
2. Open the project in Arduino IDE.
3. Install the required libraries.
4. Select the appropriate ESP32 board and port.
5. Upload the firmware.
6. Pair the device with your computer through Bluetooth.

## Future Improvements

- More accurate motion tracking.
- Improved movement filtering and stability.
- Adjustable sensitivity and calibration.
- Additional gesture recognition.
