#include <Wire.h>
#include <MPU6050.h>

MPU6050 mpu;

// Pins
const int leftIndicatorPin = 3;
const int rightIndicatorPin = 4;
const int onboardLedPin = 13;

// Timing constants
const float brakeGThreshold = -0.80;           // Braking threshold in g-force
const unsigned long flashInterval = 80;        // Flash speed in ms
const unsigned long hazardDuration = 3000;     // How long hazard stays active
const unsigned long reportInterval = 500;      // Serial debug interval

// Internal state
bool hazardActive = false;
bool flashState = false;
unsigned long hazardStartTime = 0;
unsigned long lastFlashToggle = 0;
unsigned long lastReportTime = 0;

// Filtering variables
float axF = 0, ayF = 0, azF = 0;

// Trigger debounce variables
int triggerCount = 0;
const int requiredTriggers = 50; // Number of consecutive triggers to confirm braking

// ---------------------- Helper Functions ----------------------

float filterAccel(float newValue, float &filteredValue, float alpha = 0.2) {
  filteredValue = filteredValue + alpha * (newValue - filteredValue);
  return filteredValue;
}

void setFlashOutputs(bool state) {
  digitalWrite(leftIndicatorPin, state);
  digitalWrite(rightIndicatorPin, state);
  digitalWrite(onboardLedPin, state);
}

void startHazard(unsigned long currentTime) {
  hazardActive = true;
  hazardStartTime = currentTime;
  lastFlashToggle = currentTime;
  flashState = false;
  Serial.println("⚠️ Braking Detected → Hazard Activated");
}


// Initial startup blink sequence
void startupBlink() {
  for (int i = 0; i < 5; i++) {
    setFlashOutputs(HIGH);
    delay(20);
    setFlashOutputs(LOW);
    delay(100);
  }
}



// ---------------------- Arduino Setup ----------------------

void setup() {
  Serial.begin(115200);
  Wire.begin();

  mpu.initialize();
  if (!mpu.testConnection()) {
    Serial.println("❌ ERROR: MPU6050 connection failed!");
    setFlashOutputs(LOW);
    while (1); // Stop program
  }

  pinMode(leftIndicatorPin, OUTPUT);
  pinMode(rightIndicatorPin, OUTPUT);
  pinMode(onboardLedPin, OUTPUT);

  setFlashOutputs(LOW);

  startupBlink();

  Serial.println("✅ System Ready | MPU6050 OK | Baud: 115200");
}

// ---------------------- Main Loop ----------------------

void loop() {
  int16_t axRaw, ayRaw, azRaw;
  int16_t gx, gy, gz;

  // If sensor breaks connection mid-ride → shut down outputs safely
  if (!mpu.testConnection()) {
    Serial.println("❌ ERROR: MPU6050 disconnected! Outputs off.");
    setFlashOutputs(LOW);
    hazardActive = false;
    return;
  }

  mpu.getMotion6(&axRaw, &ayRaw, &azRaw, &gx, &gy, &gz);

  unsigned long currentTime = millis();

  // Convert raw → g-force (1g = 16384 LSB)
  float axG = (float)axRaw / 16384.0;
  float ayG = (float)ayRaw / 16384.0;
  float azG = (float)azRaw / 16384.0;

  // Apply filtering
  axG = filterAccel(axG, axF);
  ayG = filterAccel(ayG, ayF);
  azG = filterAccel(azG, azF);

  // -------- Serial Debug Output --------
  if (currentTime - lastReportTime >= reportInterval) {
    lastReportTime = currentTime;
    Serial.print("aX: "); Serial.print(axG, 3);
    Serial.print(" | aY: "); Serial.print(ayG, 3);
    Serial.print(" | aZ: "); Serial.print(azG, 3);
    Serial.print(" || TriggerCount: "); Serial.println(triggerCount);
  }

  // -------- Braking Detection with Debounce --------
  if (axG < brakeGThreshold || azG < brakeGThreshold) {
    triggerCount++;
  } else {
    triggerCount = 0;
  }

  if (!hazardActive && triggerCount >= requiredTriggers) {
    startHazard(currentTime);
  }

  // -------- Hazard Flashing Logic --------
  if (hazardActive) {
    if (currentTime - hazardStartTime < hazardDuration) {

      if (currentTime - lastFlashToggle >= flashInterval) {
        flashState = !flashState;
        lastFlashToggle = currentTime;
        setFlashOutputs(flashState ? HIGH : LOW);
      }

    } else {
      setFlashOutputs(LOW);
      hazardActive = false;
      Serial.println("✅ Hazard Deactivated");
    }
  }

  // No delay – loop runs at max speed
}
