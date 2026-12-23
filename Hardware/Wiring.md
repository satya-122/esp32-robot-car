# Controller wiring

## Vehicle ESP32

| Signal | GPIO / connection |
|---|---|
| PWMA, AIN1, AIN2 | 25, 26, 27 |
| PWMB, BIN1, BIN2 | 14, 32, 33 |
| STBY | 23 |
| Mode button | 21 to ground, internal pull-up |
| HC-SR04 TRIG | 19 |
| HC-SR04 ECHO | 18 through a verified 3.3 V compatible divider |
| Horn | 22 through the external TIP122 driver |
| AO1 and AO2 | Front-left and rear-left motors in parallel |
| BO1 and BO2 | Front-right and rear-right motors in parallel |

![Vehicle wiring](Motor_Driver.png)

Use 3.3 V for TB6612FNG logic and regulated 5 V for VM. Keep the car grounds common. The protected battery supply feeds the regulator. Check the combined starting and stall current of each pair against driver limits. Disconnect external VIN power before USB testing. Verify the buzzer rating before use.

## Glove ESP32

| HW-123E | Glove ESP32 |
|---|---|
| SDA | GPIO 18 |
| SCL | GPIO 19 |
| VCC | 3V3 |
| GND | GND |

The vertical module responded at 0x68 and returned WHO_AM_I 0x70. The sketch accepts 0x70 and 0x68. Mount it so that X is near +1 g at rest. The final sketch uses axis swapping and left/right reversal.

![Sensor interfaces on separate boards](Sensor_Interfaces.png)
