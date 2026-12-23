# ESP32 4WD Robot Car with Gesture and Wi-Fi Control

Drive a four-wheel robot from a phone browser or by tilting a wearable controller. A physical button selects the active input. Both modes use the same front obstacle check and motor driver.

[Car firmware](Firmware/Car_Controller/Car_Controller.ino) · [Glove firmware](Firmware/Gesture_Controller/Gesture_Controller.ino) · [Wiring](Hardware/Wiring.md) · [Test results](Testing/Results.md) · [Project synopsis](Documentation/Synopsis.pdf)

## Prototype

| 4WD robot car | Gesture controller |
|:---:|:---:|
| [![Top view of the four-wheel chassis with the ultrasonic sensor at the front](Images/robot-car.webp)](Images/robot-car.webp) | [![ESP32 and upright motion sensor on a breadboard](Images/gesture-controller.webp)](Images/gesture-controller.webp) |
| The front sensor measures clearance before the car moves forward. | The upright sensor measures hand tilt for steering and speed control. |

### Browser controls

[![Wi-Fi mode showing a clear path at 43.9 cm, direction buttons, horn and speed slider set to 125](Images/web-controls.webp)](Images/web-controls.webp)

The dashboard shows **PATH CLEAR** at 43.9 cm in this example. The slider is set to 125 PWM counts.

## System architecture

![System architecture with glove, browser, vehicle controller and motor driver](Hardware/Architecture.png)

## How it works

| Control | Behaviour |
|---|---|
| Phone | Join `ESP32_CAR` and open `http://192.168.4.1`. Hold a direction button to move. Release to stop. The slider sets PWM from 60 to 180. |
| Glove | Hold upright for calibration. Return to neutral to arm. Tilt forward, back, left or right. Stronger tilt raises PWM from 100 to 150. |
| Mode button | Stops the car and switches the active input. The web STOP and horn remain available in either mode. |
| Front sensor | Blocks forward motion at 20 cm or less and clears at 25 cm or more. An invalid or stale reading blocks forward travel. Release and request motion again after clearance. |
| Command timeout | Gesture mode stops after 500 ms without updates. Browser mode uses 800 ms. |

## Configure the two boards

Use the Arduino IDE with the ESP32 board package and **DOIT ESP32 DEVKIT V1**. Each sketch uses the ESP32 core libraries. The glove reads sensor registers through Wire.

1. Keep motor power disconnected during setup. The vehicle sketch has motor and horn outputs enabled by default. Set both `MOTOR_OUTPUTS_ENABLED` and `HORN_OUTPUT_ENABLED` to `false` for a dry run.
2. If you need the board addresses, run the [address reader](Tools/Board_MAC/Board_MAC.ino) on each board **before** uploading the controller sketches. Read the serial monitor at 115200 baud. Record the car **AP** address and glove **STA** address. Uploading the utility replaces the sketch currently on that board.
3. In each controller folder, copy `LocalConfig.h.example` to `LocalConfig.h`. Set the matching six address bytes. For example, `02:00:00:00:00:01` becomes `{0x02,0x00,0x00,0x00,0x00,0x01}`.
4. In the car configuration, set a unique private Wi-Fi password of 12–63 ASCII characters and the glove STA address. In the glove configuration, set the car AP address. Remove the `#error` line from each **local copy** once configured. Keep the examples unchanged.
5. Upload Car_Controller to the vehicle, then Gesture_Controller to the glove. Both use channel 1. Keep the glove still and upright through calibration. Select gesture mode and hold neutral until armed.
6. Follow the [bench checks](Testing/Results.md) before enabling physical outputs. Re-upload the car sketch after changing its output flags.

**Privacy:** Keep both local headers off GitHub. For browser uploads, select only the clean public files. The ESP-NOW peer uses unencrypted packets. The address check alone does not authenticate a sender. Use the prototype in a controlled environment.

## Design choices

The driver controls one parallel motor pair per side. Changing the right pair from series to parallel resolved the reported starting issue. The final sketch sets `RIGHT_SPEED_OFFSET = 0`. Equal PWM commands do not guarantee identical wheel RPM.

The glove samples every 20 ms and normally sends every 100 ms. Each packet contains an ASCII direction (`F`, `B`, `L`, `R`, `S`) and an unsigned PWM byte. STOP uses zero. The receiver checks the source address, command and speed before processing the latest packet.

![Vehicle command decision flow](Documentation/Control_Flow.png)
