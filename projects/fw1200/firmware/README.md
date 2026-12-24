# FW-1200 ESP32 flight controller

Firmware for the FW-1200 fixed-wing RC plane. Signal flow:

```
FS-i6 transmitter -> FS-iA6B receiver --iBus--> ESP32 --> servos + ESC
                                                  ^
                                             MPU6050 gyro
```

Everything runs on board. Nothing is sent back to the transmitter.

## Wiring

| ESP32 pin | Goes to |
|---|---|
| GPIO16 | Receiver iBus SERVO port (signal) |
| GPIO25 | Aileron servo (one servo drives both ailerons via torque rods) |
| GPIO27 | Elevator servo |
| GPIO14 | Rudder servo (also steers the nose wheel) |
| GPIO13 | ESC signal |
| GPIO21 / GPIO22 | I2C SDA / SCL, shared by MPU6050, OLED and VL53L0X |
| GPIO26 | Passive buzzer (optional) |
| GPIO2 | On-board LED |

Servos and receiver are powered from the ESC's 5 V BEC, never from the ESP32 3.3 V pin. Tie all grounds together.

MPU6050: mount flat, near the centre of gravity, X arrow to the nose, on a piece of foam tape to soak up vibration.

## Modes

- **CH5 low = MANUAL**: sticks go straight to the servos.
- **CH5 mid/high = STABILIZE**: the stick sets a target angle. Centre = level, full stick = 35° bank or 25° pitch. Let go and it levels itself.
- **CH6 = ARM**: motor only runs if CH6 is flipped high while throttle is low.
- **Failsafe**: no receiver data for 0.5 s cuts the motor, levels the wings and glides slightly nose down. Also set failsafe in the FS-i6 so throttle goes low.

## Beeps (if the buzzer is fitted)

| Sound | Meaning |
|---|---|
| Short beep at power-up | Ready (keep the plane still for 2 s while the gyro calibrates) |
| Long high beep | Armed |
| Short low beep | Disarmed |
| Low tone, repeating | Receiver signal lost |
| Fast ticks | Closer than 40 cm to the ground (VL53L0X) |

## Add-ons

All optional, detected at power-up:

- **0.96" OLED (SSD1306)**: shows mode, roll, pitch and height. Only redraws while disarmed so it never slows the control loop.
- **VL53L0X**: laser distance down to the ground, up to about 2 m, for the landing beep.
- **Passive buzzer**: status beeps above.

## Libraries

ESP32Servo, Adafruit SSD1306, Adafruit GFX, Adafruit_VL53L0X (all from the Arduino Library Manager). Board: ESP32 Dev Module.

**Props off for every bench test.**
