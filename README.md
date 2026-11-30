# Arduino Obstacle Avoidance and Line Following Robot

I drove this two-wheel robot from a Logitech F310 gamepad over ESP-NOW. It also steered around obstacles using two VL53L0X distance sensors and followed lines using QRE1113 reflectance sensors. If the radio link drops, the motors stop.

**Project by Vraj Patel · high school** · Write-up and browser sim: [originalgoodusername.github.io/projects/arduino-robot/](https://originalgoodusername.github.io/projects/arduino-robot/)

![The robot on a table with its wiring exposed](media/1000010262.jpg)

<!-- HERO SLOT: a short GIF of manual driving followed by an avoidance run, floor-level side view, saved as media/drive-avoid.gif, would replace the photo above. -->

## Features

- **Gamepad driving:** left stick for drive and turn, with a 14-count deadzone.
- **Speed modes:** 65 percent by default, full speed while RB is held, 35 percent while LB is held.
- **Mode switch from the pad:** LT selects manual, RT selects obstacle avoidance.
- **Obstacle avoidance:** smoothed distances, proportional steering away from the closer side, back-up and turn when something is closer than 18 cm.
- **Link loss:** the receiver stops both motors after 300 ms without a packet. Unplugging the gamepad zeros the manual drive and turn commands. In avoidance mode the receiver keeps steering from its sensors while packets arrive.
- **Two sensors, one bus:** the VL53L0X sensors are readdressed to 0x30 and 0x31 at boot through their XSHUT pins.

## Hardware

| Part | Role |
|---|---|
| Waveshare ESP32-S3 Nano | Robot receiver |
| ESP32-S3 dev board (two USB ports) | Transmitter, USB host for the gamepad |
| Logitech F310 | Driver input, switch set to D |
| TB6612FNG | Dual motor driver, 20 kHz PWM |
| 2 × DC motors with wheels | Differential drive |
| 2 × VL53L0X | Left and right distance sensors on I2C (SDA 21, SCL 22), XSHUT on GPIO 11 and 12 |
| QRE1113 reflectance sensors | Line following on the physical robot |
| PLA chassis and cast silicone tyres | My printed chassis and tyres cast in a printed mould | <!-- src: ArduinoBot/Arduino bot.txt -->

Motor pins: left IN1/IN2/PWM on GPIO 2, 3 and 4; right on 5, 6 and 7; STBY on 8.

## Architecture

```mermaid
flowchart LR
    G[F310] -->|USB HID| T[ESP32-S3 transmitter]
    T -->|ESP-NOW broadcast, channel 1, every 20 ms| R[ESP32-S3 Nano receiver]
    D[2 × VL53L0X] -->|I2C| R
    R -->|manual: arcade mix / avoid: state machine| M[TB6612FNG] --> W[2 motors]
```

The two boards share a 5-byte packet: `int16 drive`, `int16 turn`, `uint8 mode`. Both sketches must keep it identical.

**Avoidance mode** runs a non-blocking state machine:

| State | Behaviour |
|---|---|
| Cruise | Speed eases down inside 45 cm; steering pushes away from the closer side |
| Back up | Under 18 cm, reverse for 350 ms |
| Turn | Spin toward the more open side for at least 220 ms until both sensors read beyond 45 cm; after 1.2 s, back up again |

Out-of-range readings count as 400 cm, so open space reads as far away.

## Code

| Sketch | Purpose |
|---|---|
| [code/tx_gamepad/tx_gamepad.ino](code/tx_gamepad/tx_gamepad.ino) | F310 to ESP-NOW transmitter |
| [code/rx_robot/rx_robot.ino](code/rx_robot/rx_robot.ino) | Robot receiver: motors, sensors, manual and avoidance modes, failsafe |

## Setup and build

1. Install the Arduino ESP32 board package (core 3.x; the receive callback uses the 3.x signature).
2. **Transmitter:** board "ESP32S3 Dev Module", USB CDC On Boot disabled. Install EspUsbHost. Plug the F310 (switch on D) into the native USB port; power, upload and serial go through the UART port.
3. **Receiver:** board "Waveshare ESP32-S3 Nano" or equivalent. Install the Adafruit_VL53L0X library.
4. Both sketches use Wi-Fi channel 1 and broadcast, so no MAC addresses need to be set.
5. Open the receiver's serial monitor at 115200 baud. It prints an I2C scan before and after sensor setup (expect 0x30 and 0x31), then the mode, drive and turn commands and both distances.

Lift the wheels off the table for the first power-up.

## Status

The included sketches cover manual driving, VL53L0X obstacle avoidance and link-loss stop. The physical robot also followed lines using QRE1113 sensors. The chassis carries a front ultrasonic sensor. <!-- src: ArduinoBot/Arduino bot.txt; ArduinoBot/bot/rx_robot/rx_robot.ino; dashboard/DECISIONS.md#ARDUINO_BOT_MODES -->

![Top view of the robot](media/1000010263.jpg)

![The robot with the F310 gamepad](media/1000010266.jpg)
