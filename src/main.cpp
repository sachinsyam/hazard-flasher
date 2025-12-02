#include <Wire.h>
#include <MPU6050.h>

MPU6050 mpu;

// Pins
const uint8_t leftIndicatorPin = 3;
const uint8_t rightIndicatorPin = 4;
const uint8_t onboardLedPin = 13;

// Timing constants
const float brakeGThreshold = -0.6;
const uint16_t flashInterval = 100;
const uint16_t hazardDuration = 3000;
const uint16_t reportInterval = 500;

// Internal state
bool hazardActive = false;
bool flashState = false;
unsigned long hazardStartTime = 0;
unsigned long lastFlashToggle = 0;
unsigned long lastReportTime = 0;

// Filtering variables
float axF = 0, ayF = 0, azF = 0;

// Trigger debounce variables
uint8_t triggerCount = 0;
const uint8_t requiredTriggers = 30;

// ---------------------- Faster Filtering ----------------------
inline float filterAccel(float newValue, float &f, const float alpha = 0.2f) {
  f = f + alpha * (newValue - f);
  return f;
}

// ---------------------- Output Helper ----------------------
inline void setFlashOutputs(bool state) {
  digitalWrite(leftIndicatorPin, state);
  digitalWrite(rightIndicatorPin, state);
  digitalWrite(onboardLedPin, state);
}

// ---------------------- Activate Hazard ----------------------
inline void startHazard(unsigned long now) {
  hazardActive = true;
  hazardStartTime = now;
  lastFlashToggle = now;
  flashState = false;

 // Serial.println("⚠️ Braking Detected → Hazard Activated");
}

// ---------------------- Startup Blink ----------------------
void startupBlink() {
  for (uint8_t i = 0; i < 2; i++) {
    setFlashOutputs(HIGH);
    delay(100);
    setFlashOutputs(LOW);
    delay(100);
  }
}

// ---------------------- Setup ----------------------
void setup() {
  Serial.begin(115200);
  Wire.begin();

  mpu.initialize();
  if (!mpu.testConnection()) {
  //  Serial.println("❌ ERROR: MPU6050 connection failed!");
    setFlashOutputs(LOW);
    while (1);
  }

  pinMode(leftIndicatorPin, OUTPUT);
  pinMode(rightIndicatorPin, OUTPUT);
  pinMode(onboardLedPin, OUTPUT);

  setFlashOutputs(LOW);

  startupBlink();

//  Serial.println("✅ System Ready | MPU6050 OK | Baud: 115200");
}

// ---------------------- Main Loop ----------------------
void loop() {
  int16_t axRaw, ayRaw, azRaw;
  int16_t gx, gy, gz;

  // If sensor is unplugged mid-ride, disable for safety
  if (!mpu.testConnection()) {
 //   Serial.println("❌ ERROR: MPU6050 disconnected! Outputs off.");
    setFlashOutputs(LOW);
    hazardActive = false;
    return;
  }

  // Fast burst-read of all 6 motion values
  mpu.getMotion6(&axRaw, &ayRaw, &azRaw, &gx, &gy, &gz);

  unsigned long now = millis();

  // Convert to g-force
  float axG = axRaw * 0.00006103515625f;  // (1/16384)
  float ayG = ayRaw * 0.00006103515625f;
  float azG = azRaw * 0.00006103515625f;

  // Apply low-pass filtering (fast)
  axG = filterAccel(axG, axF);
  ayG = filterAccel(ayG, ayF);
  azG = filterAccel(azG, azF);

  // -------- Debug Output --------
  if (now - lastReportTime >= reportInterval) {
    lastReportTime = now;
  //  Serial.print("aX: "); Serial.print(axG, 3);
  //  Serial.print(" | aY: "); Serial.print(ayG, 3);
  // Serial.print(" | aZ: "); Serial.print(azG, 3);
  //  Serial.print(" || TriggerCount: "); Serial.println(triggerCount);
  }

  // -------- Debounced braking detection --------
  if (axG < brakeGThreshold) {
    if (triggerCount < requiredTriggers) triggerCount++;
  } else {
    triggerCount = 0; ;
  }

  if (!hazardActive && triggerCount >= requiredTriggers) {
    startHazard(now);
  }

  // -------- Hazard Flashing Logic --------
  if (hazardActive) {
    if (now - hazardStartTime < hazardDuration) {
      if (now - lastFlashToggle >= flashInterval) {
        flashState = !flashState;
        lastFlashToggle = now;
        setFlashOutputs(flashState);
      }
    } else {
      setFlashOutputs(LOW);
      hazardActive = false;
    //  Serial.println("✅ Hazard Deactivated");
    }
  }
}
