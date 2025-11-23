//Code uses SEEED studio Xiao RP2040, Pololu DRV8825, and 100mm linear actuator with bipolar stepper motor. 

// Pins
const int stepPin = 28;
const int dirPin = 29;

// Motion config
const int maxSpeed = 500;        // Max steps/sec
const int accel = 5000;            // Steps/sec^2
const int stepsPerRev = 200;      // Just for reference

// State
volatile bool moving = false;
volatile bool stopRequested = false;
int direction = 1;
long targetSteps = 0;
long currentStep = 0;
unsigned long lastStepTime = 0;
float currentSpeed = 0;           // Steps/sec
float stepInterval = 0;          // Microseconds
float cruiseSpeed = 0;

void setup() {
  delay(2000);  // allow time for Serial to connect after reset
  Serial.begin(115200);
  while (!Serial);  // wait for Serial Monitor to open
  Serial.println("Stepper motor demo by Jason Kocher");
  Serial.println("Send 'CW 800', 'CCW 800', or 'STOP'");
  
  pinMode(stepPin, OUTPUT);
  pinMode(dirPin, OUTPUT);
  digitalWrite(stepPin, LOW);
}

void loop() {
  handleSerial();

  if (moving && !stopRequested) {
    unsigned long now = micros();
    if (now - lastStepTime >= stepInterval) {
      stepOnce();
      updateTrapezoidalSpeed();
      lastStepTime = now;
    }
  }
}

void handleSerial() {
  static String input = "";
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      input.trim();
      if (input.startsWith("CW")) {
        startMotion(1, input.substring(2).toInt());
      } else if (input.startsWith("CCW")) {
        startMotion(-1, input.substring(3).toInt());
      } else if (input == "STOP") {
        stopRequested = true;
        moving = false;
        Serial.println("Motion stopped.");
      }
      input = "";
    } else {
      input += c;
    }
  }
}

void startMotion(int dir, long steps) {
  direction = dir;
  digitalWrite(dirPin, direction == 1 ? HIGH : LOW);
  targetSteps = steps;
  currentStep = 0;
  moving = true;
  stopRequested = false;
  currentSpeed = 0;
  cruiseSpeed = maxSpeed;
  updateTrapezoidalSpeed();
  Serial.print("Starting ");
  Serial.print(direction == 1 ? "CW" : "CCW");
  Serial.print(" for ");
  Serial.print(targetSteps);
  Serial.println(" steps.");
}

void stepOnce() {
  digitalWrite(stepPin, HIGH);
  delayMicroseconds(5);  // DRV8825 step pulse width min
  digitalWrite(stepPin, LOW);
  currentStep++;

  if (currentStep >= targetSteps) {
    moving = false;
    Serial.println("Motion complete.");
  }
}

void updateTrapezoidalSpeed() {
  long accelSteps = (long)(cruiseSpeed * cruiseSpeed) / (2 * accel);
  long decelPoint = targetSteps - accelSteps;
  if (currentStep < accelSteps) {
    // Acceleration phase
    currentSpeed = sqrt(2.0 * accel * currentStep);
  } else if (currentStep >= decelPoint) {
    // Deceleration phase
    long stepsLeft = targetSteps - currentStep;
    currentSpeed = sqrt(2.0 * accel * stepsLeft);
  } else {
    // Cruise phase
    currentSpeed = cruiseSpeed;
  }

  // Clamp
  if (currentSpeed > cruiseSpeed) currentSpeed = cruiseSpeed;
  if (currentSpeed < 1) currentSpeed = 1;

  stepInterval = 1e6 / currentSpeed;  // microseconds
}
