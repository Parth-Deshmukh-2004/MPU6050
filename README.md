# MPU6050 — Gesture-Controlled Car (2× ESP32)

A hand-gesture controlled car built with two ESP32 boards and an MPU6050 motion sensor.

## How it works

- **`SNI.ino`** (sender): reads acceleration and gyroscope data from the MPU6050, connects to WiFi, and serves the readings over HTTP.
- **`SNIR.ino`** (receiver): connects to the sender over WiFi, reads the hand-tilt data, and drives the car motors through an L298N motor driver — tilt forward to drive, tilt to steer, flat hand to stop.

## Hardware

- 2× ESP32
- MPU6050 accelerometer + gyroscope
- L298N motor driver + DC motors / car chassis

## Upload

1. Open the sketch in the Arduino IDE.
2. Install the `MPU6050` library and the ESP32 board package.
3. Update the WiFi SSID/password and the sender ESP32's IP address in the sketch.
4. Upload `SNI.ino` to the sender ESP32 and `SNIR.ino` to the receiver ESP32.
