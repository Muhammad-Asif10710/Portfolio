/*
  FW-1200 fixed-wing flight controller for ESP32
  ------------------------------------------------
  Hardware: ESP32 DevKit V1, MPU6050 (I2C), FlySky receiver with i-BUS (e.g. FS-iA6B),
            3x 9 g servos (one drives both ailerons via torque rods; rudder servo also steers the nose wheel), 30 A ESC (its BEC powers the servos, NOT the ESP32 3.3 V pin).
  Libraries (Arduino Library Manager): "ESP32Servo" (Kevin Harrington),
            "Adafruit SSD1306" + "Adafruit GFX", "Adafruit_VL53L0X".
  Optional add-ons (plane flies without them; each is detected at power-up):
            0.96" OLED SSD1306 (I2C 0x3C)  - status screen, only redrawn while DISARMED
            VL53L0X laser distance (I2C 0x29) - ground proximity beep on landing approach
            Passive buzzer on GPIO26        - arm / disarm / failsafe / low-height beeps
  Board:    "ESP32 Dev Module" (esp32 core by Espressif).

  Modes (CH5 switch):  low = MANUAL (sticks go straight to servos)
                       mid/high = STABILIZE (self-levels; sticks set bank/pitch angle)
  Arming (CH6 switch): motor only runs when CH6 is high AND throttle was low when CH6 was flipped.
  Failsafe:            no receiver data for 0.5 s -> motor off, wings level, gentle nose-down glide.
                       ALSO set failsafe in the FS-i6 (throttle low) so the receiver itself is safe.
  Stabilize:           stick = target ANGLE. Centre = level, full stick = MAX_BANK_DEG / MAX_PITCH_DEG.
                       The gyro only fights changes you did not ask for. Nothing is sent back to the transmitter.

  PROPS OFF for every bench test.
*/
#include <Arduino.h>
#include <Wire.h>
#include <ESP32Servo.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_VL53L0X.h>

// ---------------- Pins ----------------
const int PIN_IBUS_RX  = 16;   // receiver i-BUS "SERVO" port signal
const int PIN_AIL      = 25;   // single aileron servo, both ailerons
const int PIN_ELEV     = 27;
const int PIN_RUDDER   = 14;   // rudder + nose-wheel steering
const int PIN_ESC      = 13;
const int PIN_SDA      = 21;
const int PIN_SCL      = 22;
const int PIN_LED      = 2;
const int PIN_BUZZER   = 26;   // passive buzzer (KY-006) signal pin

// ------------- Setup values (check on the bench) -------------
// Flip a servo if it moves the wrong way. Ailerons: right stick right -> right aileron UP, left aileron DOWN.
bool REV_AIL    = false;
bool REV_ELEV   = false;
bool REV_RUDDER = false;

// IMU mounting: MPU6050 flat, X arrow pointing to the NOSE, chips facing UP.
// If the serial monitor shows roll/pitch with the wrong sign, flip these.
const float ROLL_SIGN  = 1.0f;   // right wing down must read POSITIVE roll
const float PITCH_SIGN = 1.0f;   // nose up must read POSITIVE pitch

// Stabilize tuning (microseconds of servo travel per degree, per deg/s)
float ROLL_KP  = 8.0f,  ROLL_KD  = 0.5f;
float PITCH_KP = 10.0f, PITCH_KD = 0.6f;
const float MAX_BANK_DEG  = 35.0f;
const float MAX_PITCH_DEG = 25.0f;
const int   LOW_HEIGHT_MM = 400;            // VL53L0X: beep below this when armed
const float FAILSAFE_PITCH_DEG = -4.0f;   // glide slightly nose down
float PITCH_TRIM_DEG = 0.0f;              // raise if it slowly loses height in STABILIZE

// ---------------- i-BUS receiver ----------------
HardwareSerial IBUS(2);
uint16_t ch[14];
uint8_t  ibusBuf[32];
uint8_t  ibusIdx = 0;
uint32_t lastFrameMs = 0;

bool readIbus() {
  bool got = false;
  while (IBUS.available()) {
    uint8_t b = IBUS.read();
    if (ibusIdx == 0 && b != 0x20) continue;
    if (ibusIdx == 1 && b != 0x40) { ibusIdx = 0; continue; }
    ibusBuf[ibusIdx++] = b;
    if (ibusIdx == 32) {
      ibusIdx = 0;
      uint16_t sum = 0xFFFF;
      for (int i = 0; i < 30; i++) sum -= ibusBuf[i];
      uint16_t rx = ibusBuf[30] | (ibusBuf[31] << 8);
      if (sum == rx) {
        for (int i = 0; i < 14; i++) ch[i] = ibusBuf[2 + i * 2] | (ibusBuf[3 + i * 2] << 8);
        lastFrameMs = millis();
        got = true;
      }
    }
  }
  return got;
}

// ---------------- MPU6050 ----------------
const uint8_t MPU = 0x68;
float gyroBias[3] = {0, 0, 0};
float roll = 0, pitch = 0;      // degrees
float rollRate = 0, pitchRate = 0;  // deg/s

void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU); Wire.write(reg); Wire.write(val); Wire.endTransmission();
}

bool mpuRead(int16_t *a, int16_t *g) {
  Wire.beginTransmission(MPU); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU, 14) != 14) return false;
  int16_t r[7];
  for (int i = 0; i < 7; i++) r[i] = (Wire.read() << 8) | Wire.read();
  a[0] = r[0]; a[1] = r[1]; a[2] = r[2];
  g[0] = r[4]; g[1] = r[5]; g[2] = r[6];
  return true;
}

void mpuInit() {
  mpuWrite(0x6B, 0x00);   // wake
  mpuWrite(0x1A, 0x03);   // DLPF ~44 Hz (cuts motor vibration)
  mpuWrite(0x1B, 0x08);   // gyro +-500 deg/s -> 65.5 LSB/(deg/s)
  mpuWrite(0x1C, 0x08);   // accel +-4 g -> 8192 LSB/g
  delay(100);
  // Gyro bias: keep the plane STILL for 2 s after power-up (LED blinks fast)
  long sum[3] = {0, 0, 0}; int n = 0;
  int16_t a[3], g[3];
  uint32_t t0 = millis();
  while (millis() - t0 < 2000) {
    if (mpuRead(a, g)) { sum[0] += g[0]; sum[1] += g[1]; sum[2] += g[2]; n++; }
    digitalWrite(PIN_LED, (millis() / 100) % 2);
    delay(2);
  }
  if (n > 0) for (int i = 0; i < 3; i++) gyroBias[i] = (float)sum[i] / n;
}

void updateAttitude(float dt) {
  int16_t a[3], g[3];
  if (!mpuRead(a, g)) return;
  float gx = (g[0] - gyroBias[0]) / 65.5f;   // roll rate
  float gy = (g[1] - gyroBias[1]) / 65.5f;   // pitch rate
  float ax = a[0] / 8192.0f, ay = a[1] / 8192.0f, az = a[2] / 8192.0f;
  float accRoll  = atan2f(ay, az) * 57.2958f;
  float accPitch = atan2f(ax, sqrtf(ay * ay + az * az)) * 57.2958f;   // nose up -> +
  rollRate  = ROLL_SIGN * gx;
  pitchRate = PITCH_SIGN * -gy;
  // Complementary filter: trust gyro short-term, accel long-term
  const float k = 0.98f;
  roll  = k * (roll  + rollRate  * dt) + (1 - k) * (ROLL_SIGN  * accRoll);
  pitch = k * (pitch + pitchRate * dt) + (1 - k) * (PITCH_SIGN * accPitch);
}

// ---------------- Add-ons: OLED, distance sensor, buzzer ----------------
Adafruit_SSD1306 oled(128, 64, &Wire, -1);
Adafruit_VL53L0X tof;
bool hasOled = false, hasTof = false;
int  heightMm = -1;              // -1 = no reading / out of range
ESP32PWM buzzer;
uint32_t beepUntil = 0;

void beep(int freq, int ms) {
  buzzer.writeTone(freq);
  beepUntil = millis() + ms;
}
void serviceBuzzer() {
  if (beepUntil && millis() > beepUntil) { buzzer.writeScaled(0.0); beepUntil = 0; }
}
void readTof() {
  if (!hasTof || !tof.isRangeComplete()) return;
  int mm = tof.readRangeResult();
  heightMm = (mm > 0 && mm < 2000) ? mm : -1;
}
void drawOled(bool stab, bool failsafe) {
  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  oled.setTextSize(2); oled.setCursor(0, 0);
  oled.print(failsafe ? "NO RX" : (stab ? "STAB" : "MANUAL"));
  oled.setTextSize(1);
  oled.setCursor(0, 22); oled.printf("Roll  %6.1f", roll);
  oled.setCursor(0, 32); oled.printf("Pitch %6.1f", pitch);
  oled.setCursor(0, 42);
  if (heightMm >= 0) oled.printf("Height %4d mm", heightMm); else oled.print("Height  --");
  oled.setCursor(0, 54); oled.print("SAFE - flip CH6 to arm");
  oled.display();
}

// ---------------- Outputs ----------------
Servo sAil, sElev, sRud, sEsc;

int clampUs(float us) { return (int)constrain(us, 1000.0f, 2000.0f); }
int rev(int us, bool r) { return r ? 3000 - us : us; }
float stick(uint16_t v) { return constrain(((int)v - 1500) / 500.0f, -1.0f, 1.0f); }  // -1..1

bool armed = false;
bool armSwitchPrev = true;   // treat as "was high" so arming needs a fresh flip

void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT);
  for (int i = 0; i < 14; i++) ch[i] = 1500;
  ch[2] = 1000;  // throttle low until receiver talks

  IBUS.begin(115200, SERIAL_8N1, PIN_IBUS_RX, -1);
  Wire.begin(PIN_SDA, PIN_SCL, 400000);

  ESP32PWM::allocateTimer(0); ESP32PWM::allocateTimer(1);
  sAil.setPeriodHertz(50);   sAil.attach(PIN_AIL, 1000, 2000);
  sElev.setPeriodHertz(50);  sElev.attach(PIN_ELEV, 1000, 2000);
  sRud.setPeriodHertz(50);   sRud.attach(PIN_RUDDER, 1000, 2000);
  sEsc.setPeriodHertz(50);   sEsc.attach(PIN_ESC, 1000, 2000);
  sEsc.writeMicroseconds(1000);   // motor off

  buzzer.attachPin(PIN_BUZZER, 2000, 10);
  buzzer.writeScaled(0.0);

  mpuInit();

  hasOled = oled.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  if (hasOled) { oled.clearDisplay(); oled.display(); }
  hasTof = tof.begin(0x29, false, &Wire);
  if (hasTof) tof.startRangeContinuous(50);

  beep(2000, 150);   // ready
  Serial.printf("FW-1200 ready  OLED:%s  VL53L0X:%s\n", hasOled ? "yes" : "no", hasTof ? "yes" : "no");
}

void loop() {
  static uint32_t lastUs = micros();
  static uint32_t lastPrint = 0;
  uint32_t now = micros();
  float dt = (now - lastUs) * 1e-6f;
  if (dt < 0.004f) return;          // ~250 Hz loop
  lastUs = now;

  readIbus();
  updateAttitude(dt);

  bool failsafe = (millis() - lastFrameMs) > 500;
  float sRoll  = stick(ch[0]);
  float sPitch = stick(ch[1]);
  int   thr    = constrain((int)ch[2], 1000, 2000);
  float sYaw   = stick(ch[3]);
  bool  stab   = ch[4] > 1300;
  bool  armSw  = ch[5] > 1700;

  // Arming: switch must go low->high while throttle is low
  bool wasArmed = armed;
  static bool wasFailsafe = false;
  if (failsafe || !armSw) armed = false;
  else if (armSw && !armSwitchPrev && thr < 1100) armed = true;
  armSwitchPrev = failsafe ? true : armSw;
  if (armed && !wasArmed) beep(2500, 400);          // armed: long high beep
  if (!armed && wasArmed) beep(1200, 200);          // disarmed: short low beep
  if (failsafe && !wasFailsafe) beep(800, 1000);    // signal lost
  wasFailsafe = failsafe;

  float ailOut, eleOut;  // -500..+500 us around centre
  if (failsafe) {
    stab = true;
    sRoll = 0; sYaw = 0;
    sPitch = FAILSAFE_PITCH_DEG / MAX_PITCH_DEG;
    thr = 1000;
  }

  if (stab) {
    float tgtRoll  = sRoll * MAX_BANK_DEG;
    float tgtPitch = sPitch * MAX_PITCH_DEG + PITCH_TRIM_DEG;
    if (failsafe) tgtPitch = FAILSAFE_PITCH_DEG;
    ailOut = ROLL_KP  * (tgtRoll  - roll)  - ROLL_KD  * rollRate;
    eleOut = PITCH_KP * (tgtPitch - pitch) - PITCH_KD * pitchRate;
  } else {
    ailOut = sRoll * 500.0f;
    eleOut = sPitch * 500.0f;
  }
  ailOut = constrain(ailOut, -400.0f, 400.0f);
  eleOut = constrain(eleOut, -400.0f, 400.0f);

  sAil.writeMicroseconds(rev(clampUs(1500 + ailOut), REV_AIL));
  sElev.writeMicroseconds(rev(clampUs(1500 + eleOut), REV_ELEV));
  sRud.writeMicroseconds(rev(clampUs(1500 + sYaw * 500.0f), REV_RUDDER));
  sEsc.writeMicroseconds(armed ? thr : 1000);

  digitalWrite(PIN_LED, failsafe ? (millis() / 250) % 2 : armed);

  // Add-ons (kept out of the control path's way)
  readTof();
  static uint32_t lastWarn = 0, lastOled = 0;
  if (armed && heightMm >= 0 && heightMm < LOW_HEIGHT_MM && millis() - lastWarn > 300) {
    lastWarn = millis(); beep(3000, 60);           // fast ticks close to the ground
  }
  if (failsafe && !beepUntil && millis() - lastWarn > 1500) { lastWarn = millis(); beep(800, 300); }
  serviceBuzzer();
  // OLED takes ~25 ms to redraw, so only refresh it on the ground (disarmed)
  if (hasOled && !armed && millis() - lastOled > 250) { lastOled = millis(); drawOled(stab, failsafe); }

  if (millis() - lastPrint > 200) {   // Serial Monitor at 115200 for bench checks
    lastPrint = millis();
    Serial.printf("roll %6.1f pitch %6.1f h %4d | ch1 %4u ch2 %4u ch3 %4u ch4 %4u ch5 %4u ch6 %4u | %s %s %s\n",
                  roll, pitch, heightMm, ch[0], ch[1], ch[2], ch[3], ch[4], ch[5],
                  stab ? "STAB" : "MANUAL", armed ? "ARMED" : "safe", failsafe ? "FAILSAFE" : "");
  }
}
