#include <Wire.h>
#include <MPU6050.h>

MPU6050 mpu;

// Pins
const int leftIndicatorPin = 3;
const int rightIndicatorPin = 4;
const int onboardLedPin = 13;

// Timing constants
const int brakeThreshold = -8000;             // Braking threshold (accel raw)
const unsigned long flashInterval = 150;      // Flash speed in ms
const unsigned long hazardDuration = 3000;    // How long hazard stays active
const unsigned long reportInterval = 500;     // Serial report interval (ms)

// Internal state
bool hazardActive = false;
bool flashState = false;
unsigned long hazardStartTime = 0;
unsigned long lastFlashToggle = 0;
unsigned long lastReportTime = 0;

void setup() {
  Serial.begin(115200);
  Wire.begin();

  mpu.initialize();
  if (!mpu.testConnection()) {
    Serial.println("MPU6050 connection failed!");
    while (1); // Halt
  }

  pinMode(leftIndicatorPin, OUTPUT);
  pinMode(rightIndicatorPin, OUTPUT);
  pinMode(onboardLedPin, OUTPUT);

  digitalWrite(leftIndicatorPin, LOW);
  digitalWrite(rightIndicatorPin, LOW);
  digitalWrite(onboardLedPin, LOW);

  Serial.println("✅ System Ready | MPU6050 OK | Baud: 115200");
}

void loop() {
  int16_t ax, ay, az;
  int16_t gx, gy, gz;
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

  unsigned long currentTime = millis();

  // ✅ Print to Serial Monitor at fixed intervals
  if (currentTime - lastReportTime >= reportInterval) {
    lastReportTime = currentTime;
    Serial.print("Accel X: "); Serial.print(ax);
    Serial.print(" | Y: "); Serial.print(ay);
    Serial.print(" | Z: "); Serial.print(az);
    Serial.print(" || Gyro X: "); Serial.print(gx);
    Serial.print(" | Y: "); Serial.print(gy);
    Serial.print(" | Z: "); Serial.println(gz);
  }

  // ✅ Detect braking
  if (!hazardActive && (az < brakeThreshold || ax < brakeThreshold)) {
    hazardActive = true;
    hazardStartTime = currentTime;
    lastFlashToggle = currentTime;
    flashState = false;
    Serial.println("⚠️ Braking Detected → Hazard Activated");
    Serial.print("Accel X: "); Serial.print(ax);
    Serial.print(" | Y: "); Serial.print(ay);
    Serial.print(" | Z: "); Serial.print(az);
    Serial.print(" || Gyro X: "); Serial.print(gx);
    Serial.print(" | Y: "); Serial.print(gy);
    Serial.print(" | Z: "); Serial.println(gz);
  }

  // ✅ Handle hazard flashing
  if (hazardActive) {
    if (currentTime - hazardStartTime < hazardDuration) {
      if (currentTime - lastFlashToggle >= flashInterval) {
        flashState = !flashState;
        lastFlashToggle = currentTime;

        // Alternate flash left/right
        digitalWrite(leftIndicatorPin, flashState ? HIGH : LOW);
        digitalWrite(rightIndicatorPin, flashState ? HIGH : LOW);
        digitalWrite(onboardLedPin, flashState ? HIGH : LOW); // Onboard confirmation
      }
    } else {
      digitalWrite(leftIndicatorPin, LOW);
      digitalWrite(rightIndicatorPin, LOW);
      digitalWrite(onboardLedPin, LOW);
      hazardActive = false;
      Serial.println("✅ Hazard Deactivated");
    }
  }

  // No delay — loop runs continuously
}
