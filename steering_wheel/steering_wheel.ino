#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SH110X.h>
#include <math.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
#define I2C_ADDRESS 0x3C // Change to 0x3D if blank

Adafruit_MPU6050 mpu;
Adafruit_SH1106G display = Adafruit_SH1106G(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// 2-zone Left/Right grip pins
const int LEFT_GRIP_PIN  = 25;
const int RIGHT_GRIP_PIN = 26;

// Set true for active-LOW touch modules/switches (INPUT_PULLUP).
// Set false if your touch sensor outputs HIGH (3.3V) when grabbed.
const bool TOUCH_ACTIVE_LOW = true;

// Gyro Z integration state
float gyroZBias = 0.0f;
float wheelAngleDeg = 0.0f;
unsigned long lastLoopMs = 0;
bool mpuOk = false;

const float WHEEL_DIR_SIGN = -1.0f;
const float ANGLE_DECAY_PER_SEC = 0.96f;

// Simple alert timers
unsigned long oneHandStartMs = 0;
unsigned long noGripStartMs = 0;
unsigned long alertHoldUntilMs = 0;
const char* activeAlert = "SAFE DRIVE";

// Thick rotating ring split into Left and Right halves
// Hollow when released, solidly filled when grabbed
void drawThickSplitWheel(int cx, int cy, int rOuter, int rInner, float angleDeg, bool leftGrabbed, bool rightGrabbed) {
  const float gapDeg = 8.0f;   // Visible gap separating left and right halves
  const int stepDeg  = 3;

  auto drawRingHalf = [&](float startDeg, float endDeg, bool filled) {
    int prevOx = 0, prevOy = 0, prevIx = 0, prevIy = 0;
    bool first = true;

    for (float a = startDeg; a <= endDeg; a += stepDeg) {
      float rad = (a + angleDeg) * (float)DEG_TO_RAD;
      float c = cosf(rad);
      float s = sinf(rad);

      int ox = cx + (int)lroundf(rOuter * c);
      int oy = cy + (int)lroundf(rOuter * s);
      int ix = cx + (int)lroundf(rInner * c);
      int iy = cy + (int)lroundf(rInner * s);

      if (filled) {
        display.drawLine(ix, iy, ox, oy, SH110X_WHITE);
      } else {
        if (first) {
          display.drawLine(ix, iy, ox, oy, SH110X_WHITE);
        } else {
          display.drawLine(prevOx, prevOy, ox, oy, SH110X_WHITE);
          display.drawLine(prevIx, prevIy, ix, iy, SH110X_WHITE);
        }
      }

      prevOx = ox; prevOy = oy;
      prevIx = ix; prevIy = iy;
      first = false;
    }

    if (!filled) {
      float endRad = (endDeg + angleDeg) * (float)DEG_TO_RAD;
      int ox = cx + (int)lroundf(rOuter * cosf(endRad));
      int oy = cy + (int)lroundf(rOuter * sinf(endRad));
      int ix = cx + (int)lroundf(rInner * cosf(endRad));
      int iy = cy + (int)lroundf(rInner * sinf(endRad));
      display.drawLine(ix, iy, ox, oy, SH110X_WHITE);
    }
  };

  // Right Half & Left Half
  drawRingHalf(-90.0f + gapDeg, 90.0f - gapDeg, rightGrabbed);
  drawRingHalf(90.0f + gapDeg, 270.0f - gapDeg, leftGrabbed);

  // Center hub & spokes
  float rad = angleDeg * (float)DEG_TO_RAD;
  float cosA = cosf(rad);
  float sinA = sinf(rad);

  auto rotX = [&](float lx, float ly) -> int {
    return cx + (int)lroundf(lx * cosA - ly * sinA);
  };
  auto rotY = [&](float lx, float ly) -> int {
    return cy + (int)lroundf(lx * sinA + ly * cosA);
  };

  display.fillCircle(cx, cy, 4, SH110X_WHITE);
  display.drawLine(rotX(-rInner + 1, 0), rotY(-rInner + 1, 0), rotX(-4, 0), rotY(-4, 0), SH110X_WHITE);
  display.drawLine(rotX(rInner - 1, 0),  rotY(rInner - 1, 0),  rotX(4, 0),  rotY(4, 0),  SH110X_WHITE);
  display.drawLine(rotX(0, rInner - 1),  rotY(0, rInner - 1),  rotX(0, 4),  rotY(0, 4),  SH110X_WHITE);

  // Top center alignment dot inside the gap
  display.fillCircle(rotX(0, -((rOuter + rInner) / 2)), rotY(0, -((rOuter + rInner) / 2)), 1, SH110X_WHITE);
}

void setAlert(const char* msg, unsigned long holdMs) {
  activeAlert = msg;
  alertHoldUntilMs = millis() + holdMs;
}

bool readGripZone(int pin) {
  int val = digitalRead(pin);
  return TOUCH_ACTIVE_LOW ? (val == LOW) : (val == HIGH);
}

void setup() {
  Serial.begin(115200);
  delay(500);

  if (TOUCH_ACTIVE_LOW) {
    pinMode(LEFT_GRIP_PIN, INPUT_PULLUP);
    pinMode(RIGHT_GRIP_PIN, INPUT_PULLUP);
  } else {
    pinMode(LEFT_GRIP_PIN, INPUT);
    pinMode(RIGHT_GRIP_PIN, INPUT);
  }

  Wire.begin(21, 22);

  if (!display.begin(I2C_ADDRESS, true)) {
    Serial.println(F("SH1106 allocation failed"));
    for (;;) delay(10);
  }

  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SH110X_WHITE);
  display.setCursor(0, 10);
  display.println("Init MPU6050...");
  display.display();

  mpuOk = mpu.begin();
  if (mpuOk) {
    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  } else {
    Serial.println("MPU6050 not found");
    display.clearDisplay();
    display.setCursor(0, 10);
    display.println("MPU6050 Not Found!");
    display.display();
    delay(800);
  }

  // Calibrate stationary gyro Z bias
  display.clearDisplay();
  display.setCursor(0, 8);
  display.println("Keep wheel STILL");
  display.println("Calibrating...");
  display.display();

  const int SAMPLES = 60;
  float gzSum = 0.0f;
  sensors_event_t a, g, temp;

  for (int i = 0; i < SAMPLES; i++) {
    if (mpuOk && mpu.getEvent(&a, &g, &temp)) {
      gzSum += g.gyro.z;
    }
    delay(20);
  }
  if (mpuOk) {
    gyroZBias = gzSum / SAMPLES;
  }

  lastLoopMs = millis();
  Serial.println("t_ms,l_grab,r_grab,state,angle_deg,alert");
}

void loop() {
  unsigned long now = millis();
  float dt = (now - lastLoopMs) / 1000.0f;
  if (dt <= 0.0f) dt = 0.001f;
  if (dt > 0.25f) dt = 0.25f;
  lastLoopMs = now;

  bool lGrab = readGripZone(LEFT_GRIP_PIN);
  bool rGrab = readGripZone(RIGHT_GRIP_PIN);

  const char* state = "NO_GRIP";
  if (lGrab && rGrab) state = "BOTH";
  else if (lGrab)     state = "LEFT";
  else if (rGrab)     state = "RIGHT";

  sensors_event_t a, g, temp;
  float gzCorr = 0.0f;
  bool gotMpu = mpuOk && mpu.getEvent(&a, &g, &temp);

  if (gotMpu) {
    gzCorr = g.gyro.z - gyroZBias;
    if (fabsf(gzCorr) < 0.04f) gzCorr = 0.0f;
    wheelAngleDeg += WHEEL_DIR_SIGN * (gzCorr * RAD_TO_DEG) * dt;
    wheelAngleDeg *= powf(ANGLE_DECAY_PER_SEC, dt);

    while (wheelAngleDeg > 180.0f)  wheelAngleDeg -= 360.0f;
    while (wheelAngleDeg < -180.0f) wheelAngleDeg += 360.0f;

    float latG = fabsf(a.acceleration.y) / 9.81f;

    // 1. Sharp / fast turn
    if (latG > 0.40f && fabsf(gzCorr) > 0.8f) {
      setAlert("SLOW DOWN!", 1500);
    }
    // 2. Sudden swerve without both hands
    else if (fabsf(gzCorr) > 2.2f && !(lGrab && rGrab)) {
      setAlert("HOLD WHEEL!", 1500);
    }
  }

  // 3. Both hands off for > 3 seconds
  if (!lGrab && !rGrab) {
    if (noGripStartMs == 0) noGripStartMs = now;
    if (now - noGripStartMs > 3000) {
      setAlert("HANDS ON!", 1000);
    }
  } else {
    noGripStartMs = 0;
  }

  // 4. Only one hand on for > 5 seconds
  if (lGrab ^ rGrab) {
    if (oneHandStartMs == 0) oneHandStartMs = now;
    if (now - oneHandStartMs > 5000) {
      setAlert("HOLD BOTH!", 1000);
    }
  } else {
    oneHandStartMs = 0;
  }

  if (now > alertHoldUntilMs) {
    activeAlert = "SAFE DRIVE";
  }

  // Render OLED
  display.clearDisplay();
  display.setTextColor(SH110X_WHITE);

  drawThickSplitWheel(30, 31, 24, 16, wheelAngleDeg, lGrab, rGrab);

  display.setTextSize(1);
  display.setCursor(62, 6);
  display.print("GRIP:");
  display.println(state);

  display.setCursor(62, 20);
  display.print("ANG:");
  display.print((int)lroundf(wheelAngleDeg));
  display.println("d");

  display.setCursor(62, 34);
  display.print("L:");
  display.print(lGrab ? "ON " : "-- ");
  display.print("R:");
  display.println(rGrab ? "ON" : "--");

  display.drawFastHLine(0, 51, 128, SH110X_WHITE);
  display.setCursor(2, 54);
  display.print(activeAlert);

  display.display();

  // Simple Serial CSV log
  Serial.print(now); Serial.print(",");
  Serial.print(lGrab ? 1 : 0); Serial.print(",");
  Serial.print(rGrab ? 1 : 0); Serial.print(",");
  Serial.print(state); Serial.print(",");
  Serial.print(wheelAngleDeg, 1); Serial.print(",");
  Serial.println(activeAlert);

  delay(35);
}