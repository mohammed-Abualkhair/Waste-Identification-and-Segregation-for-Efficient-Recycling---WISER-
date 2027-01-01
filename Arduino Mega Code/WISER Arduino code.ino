#include <Servo.h>
#include <CheapStepper.h>
#include <EEPROM.h>

// Main components
const int PROX_PIN = 6;
const int IR_PIN = 40;
const int SERVO_PIN = 7;
const int RAIN_PIN = A0;
const int BUZZER_PIN = 13;

// TCS3200 colour sensor
const int COLOR_S0 = 2;
const int COLOR_S1 = 3;
const int COLOR_S2 = A5;
const int COLOR_S3 = A6;
const int COLOR_OUT = A7;

// Sensor settings
const int METAL_DETECTED = LOW;
const int IR_DETECTED = LOW;
const int WET_THRESHOLD = 650;

// Motor settings
const int SERVO_HOME = 90;
const int SERVO_RELEASE = SERVO_HOME + 100;

const long STEPS_PER_REV = 4096;
const bool STEPPER_OUT_DIRECTION = true;

const unsigned long SORT_WAIT_MS = 3000;
const unsigned long SERVO_MOVE_MS = 1000;
const unsigned long SENSOR_SETTLE_MS = 2000;
const unsigned long CLEAR_TIME_MS = 500;

// White calibration settings
const float WHITE_MIN_LEVEL = 0.70;
const float WHITE_MAX_LEVEL = 1.30;
const float WHITE_MIN_BALANCE = 0.85;

const int MAX_WHITE_SAMPLES = 10;

// EEPROM layout:
// Address 0: identification
// Address 4: number of samples
// Address 5 onward: RGB references
const unsigned long EEPROM_MAGIC = 0x57495331UL;
const int EEPROM_COUNT_ADDRESS = 4;
const int EEPROM_DATA_ADDRESS = 5;

float whiteRed[MAX_WHITE_SAMPLES];
float whiteGreen[MAX_WHITE_SAMPLES];
float whiteBlue[MAX_WHITE_SAMPLES];

int whiteSampleCount = 0;

Servo servo;
CheapStepper stepper(8, 9, 10, 11);

bool waitingForClear = false;
bool clearTimerRunning = false;
unsigned long clearStartedAt = 0;

void setup() {
  Serial.begin(9600);

  pinMode(PROX_PIN, INPUT_PULLUP);
  pinMode(IR_PIN, INPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  pinMode(COLOR_S0, OUTPUT);
  pinMode(COLOR_S1, OUTPUT);
  pinMode(COLOR_S2, OUTPUT);
  pinMode(COLOR_S3, OUTPUT);
  pinMode(COLOR_OUT, INPUT);

  // Output frequency scaling: 20%.
  digitalWrite(COLOR_S0, HIGH);
  digitalWrite(COLOR_S1, LOW);

  servo.attach(SERVO_PIN);
  servo.write(SERVO_HOME);
  stepper.setRpm(10);

  loadCalibrations();

  Serial.println("WISER: sequential sorting");
  Serial.println("Metal: +90 degrees");
  Serial.println("Wet waste: +180 degrees");
  Serial.println("White paper: -90 degrees");
  Serial.println("General waste: home position");
  Serial.println("W: add and permanently save white sample");
  Serial.println("C: clear all saved white samples");
}

void loop() {
  if (Serial.available() > 0) {
    char command = Serial.read();

    if (command == 'w' || command == 'W') {
      calibrateWhite();
    } else if (command == 'c' || command == 'C') {
      whiteSampleCount = 0;
      saveCalibrations();

      waitingForClear = true;
      clearTimerRunning = false;

      Serial.println("All saved white samples cleared.");
    }
  }

  bool objectDetected =
      digitalRead(IR_PIN) == IR_DETECTED;

  if (waitingForClear) {
    if (objectDetected) {
      clearTimerRunning = false;
    } else {
      if (!clearTimerRunning) {
        clearStartedAt = millis();
        clearTimerRunning = true;
      }

      if (millis() - clearStartedAt >= CLEAR_TIME_MS) {
        waitingForClear = false;
        clearTimerRunning = false;

        Serial.println("IR cleared. Ready for the next item.");
      }
    }

    return;
  }

  if (objectDetected) {
    waitingForClear = true;
    clearTimerRunning = false;

    Serial.println();
    Serial.println("IR: item detected. Starting checks.");

    tone(BUZZER_PIN, 500, 150);
    delay(SENSOR_SETTLE_MS);

    checkAndSort();
  }
}

void checkAndSort() {
  // 1. Metal
  int proximityReading = digitalRead(PROX_PIN);

  Serial.print("Proximity raw: ");
  Serial.print(proximityReading);
  Serial.print("  Metal: ");

  if (proximityReading == METAL_DETECTED) {
    Serial.println("YES");
    sortItem(90, 3000);
    return;
  }

  Serial.println("NO");

  // 2. Wet waste
  int rainReading = analogRead(RAIN_PIN);

  Serial.print("Moisture reading: ");
  Serial.print(rainReading);
  Serial.print("  Wet: ");

  if (rainReading < WET_THRESHOLD) {
    Serial.println("YES");
    sortItem(180, 2000);
    return;
  }

  Serial.println("NO");

  // 3. White matching any calibration
  if (whiteSampleCount > 0) {
    if (detectWhite()) {
      Serial.println("White: YES");

      // Negative angle means opposite direction.
      sortItem(-90, 1000);
      return;
    }

    Serial.println("White: NO");
  } else {
    Serial.println("White: unavailable. Send W to calibrate.");
  }

  // 4. General waste: release at home
  Serial.println("No match. Releasing into general waste.");
  sortItem(0, 1500);
}

void sortItem(int stepperDegrees, int frequency) {
  int magnitude = abs(stepperDegrees);

  int steps =
      (STEPS_PER_REV * magnitude + 180L) / 360L;

  bool direction = STEPPER_OUT_DIRECTION;

  if (stepperDegrees < 0) {
    direction = !STEPPER_OUT_DIRECTION;
  }

  tone(BUZZER_PIN, frequency, 300);
  delay(350);

  if (steps > 0) {
    Serial.print("Moving stepper ");
    Serial.print(stepperDegrees);
    Serial.println(" degrees.");

    stepper.move(direction, steps);
  } else {
    Serial.println("Stepper stays at home.");
  }

  Serial.println("Waiting 3 seconds before release.");
  delay(SORT_WAIT_MS);

  Serial.print("Moving servo ");
  Serial.print(SERVO_RELEASE - SERVO_HOME);
  Serial.println(" degrees.");

  servo.write(SERVO_RELEASE);
  delay(SERVO_MOVE_MS);

  servo.write(SERVO_HOME);
  delay(SERVO_MOVE_MS);

  if (steps > 0) {
    Serial.println("Returning stepper home.");
    stepper.move(!direction, steps);
  }

  Serial.println("Sorting cycle complete.");
}

float readColorFrequency(int s2State, int s3State) {
  digitalWrite(COLOR_S2, s2State);
  digitalWrite(COLOR_S3, s3State);
  delay(3);

  // Discard the first pulse after switching filters.
  pulseIn(COLOR_OUT, LOW, 25000UL);

  unsigned long totalWidth = 0;

  for (int sample = 0; sample < 5; sample++) {
    unsigned long width =
        pulseIn(COLOR_OUT, LOW, 25000UL);

    if (width == 0) {
      return 0;
    }

    totalWidth += width;
  }

  return 500000.0 / (totalWidth / 5.0);
}

void calibrateWhite() {
  waitingForClear = true;
  clearTimerRunning = false;

  if (whiteSampleCount >= MAX_WHITE_SAMPLES) {
    Serial.println("Storage full: 10 white samples saved.");
    Serial.println("Send C to clear all samples.");
    return;
  }

  Serial.println("Adding white sample. Hold the paper still.");

  float redTotal = 0;
  float greenTotal = 0;
  float blueTotal = 0;

  for (int sample = 0; sample < 10; sample++) {
    float red = readColorFrequency(LOW, LOW);
    float green = readColorFrequency(HIGH, HIGH);
    float blue = readColorFrequency(LOW, HIGH);

    if (red == 0 || green == 0 || blue == 0) {
      Serial.println("Calibration failed: invalid colour signal.");
      Serial.println("Previous samples retained.");
      return;
    }

    redTotal += red;
    greenTotal += green;
    blueTotal += blue;

    delay(20);
  }

  int index = whiteSampleCount;

  whiteRed[index] = redTotal / 10.0;
  whiteGreen[index] = greenTotal / 10.0;
  whiteBlue[index] = blueTotal / 10.0;

  whiteSampleCount++;
  saveCalibrations();

  Serial.print("White sample ");
  Serial.print(whiteSampleCount);
  Serial.print(" permanently saved. R: ");
  Serial.print(whiteRed[index], 0);
  Serial.print("  G: ");
  Serial.print(whiteGreen[index], 0);
  Serial.print("  B: ");
  Serial.println(whiteBlue[index], 0);

  Serial.println("Remove the paper and clear IR before sorting.");
}

bool detectWhite() {
  float red = readColorFrequency(LOW, LOW);
  float green = readColorFrequency(HIGH, HIGH);
  float blue = readColorFrequency(LOW, HIGH);

  Serial.print("R Hz: ");
  Serial.print(red, 0);
  Serial.print("  G Hz: ");
  Serial.print(green, 0);
  Serial.print("  B Hz: ");
  Serial.println(blue, 0);

  if (red == 0 || green == 0 || blue == 0) {
    Serial.println("No valid colour signal.");
    return false;
  }

  for (int index = 0; index < whiteSampleCount; index++) {
    float r = red / whiteRed[index];
    float g = green / whiteGreen[index];
    float b = blue / whiteBlue[index];

    float brightest = max(r, max(g, b));
    float darkest = min(r, min(g, b));

    Serial.print("Sample ");
    Serial.print(index + 1);
    Serial.print(" relative RGB: ");
    Serial.print(r, 2);
    Serial.print("/");
    Serial.print(g, 2);
    Serial.print("/");
    Serial.println(b, 2);

    bool matches =
        darkest >= WHITE_MIN_LEVEL &&
        brightest <= WHITE_MAX_LEVEL &&
        darkest >= brightest * WHITE_MIN_BALANCE;

    if (matches) {
      Serial.print("Matched white sample ");
      Serial.println(index + 1);
      return true;
    }
  }

  return false;
}

void saveCalibrations() {
  // Invalidate storage until all data has been written.
  unsigned long invalidMagic = 0;
  EEPROM.put(0, invalidMagic);

  int address = EEPROM_DATA_ADDRESS;

  for (int index = 0; index < whiteSampleCount; index++) {
    EEPROM.put(address, whiteRed[index]);
    address += sizeof(float);

    EEPROM.put(address, whiteGreen[index]);
    address += sizeof(float);

    EEPROM.put(address, whiteBlue[index]);
    address += sizeof(float);
  }

  EEPROM.update(
      EEPROM_COUNT_ADDRESS,
      (byte)whiteSampleCount
  );

  EEPROM.put(0, EEPROM_MAGIC);
}

void loadCalibrations() {
  unsigned long storedMagic = 0;
  EEPROM.get(0, storedMagic);

  whiteSampleCount = 0;

  if (storedMagic != EEPROM_MAGIC) {
    Serial.println("No saved white calibration. Send W to add one.");
    return;
  }

  int count = EEPROM.read(EEPROM_COUNT_ADDRESS);

  if (count > MAX_WHITE_SAMPLES) {
    Serial.println("Invalid calibration storage. Send W to recalibrate.");
    return;
  }

  int address = EEPROM_DATA_ADDRESS;

  for (int index = 0; index < count; index++) {
    EEPROM.get(address, whiteRed[index]);
    address += sizeof(float);

    EEPROM.get(address, whiteGreen[index]);
    address += sizeof(float);

    EEPROM.get(address, whiteBlue[index]);
    address += sizeof(float);

    // Also rejects zero, negative, infinite, and NaN values.
    if (!(whiteRed[index] > 0 &&
          whiteRed[index] <= 500000.0 &&
          whiteGreen[index] > 0 &&
          whiteGreen[index] <= 500000.0 &&
          whiteBlue[index] > 0 &&
          whiteBlue[index] <= 500000.0)) {
      Serial.println("Invalid saved sample. Send C, then recalibrate.");
      return;
    }
  }

  whiteSampleCount = count;

  Serial.print("Loaded saved white samples: ");
  Serial.println(whiteSampleCount);
}
