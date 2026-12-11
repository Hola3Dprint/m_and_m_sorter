#include <Wire.h>
#include <Servo.h>
#include <EEPROM.h>
#include <Adafruit_TCS34725.h>
#include <stddef.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

Servo slider;
Servo chute;

const int SLIDER_PIN = 10;
const int CHUTE_PIN = 9;

const float SLIDER_MIN = 35.0f;
const float SENSOR_ANGLE = 107.5f;
const float SLIDER_DROP_ANGLE = 133.0f;
const int DROP_HOLD_MS = 250;
const int CHUTE_SETTLE_MS = 300;
const float CHUTE_APPROACH_TRAVEL = 9.0f;
const int CHUTE_APPROACH_SETTLE_MS = 450;

const float PICKUP_SHAKE_TRAVEL = 20.0f;
const int PICKUP_SHAKE_HALF_CYCLE_MS = 40;
const int PICKUP_SHAKE_COUNT = 2;

const float DEFAULT_CHUTE_MIN = 15.0f;
const float DEFAULT_CHUTE_MAX = 120.0f;

const float SERVO_MIN_ANGLE = 0.0f;
const float SERVO_MAX_ANGLE = 180.0f;

const float SPEED_MULTIPLIER = 1.6445f;
const float SLIDER_STEP = 0.5f;

const int SLIDER_STEP_MS =
    int(20.0f / (SPEED_MULTIPLIER * 2.0f) + 0.5f);

// Slow down 40 degrees after the minimum: 35 + 40 = 75.
const float SLOW_START_ANGLE = SLIDER_MIN + 40.0f;
const float SLOW_SPEED_FACTOR = 0.70f;

const char *const colors[] = {
  "Empty", "Red", "Orange", "Yellow", "Blue", "Green", "Brown"
};

const int SAMPLE_COUNT = 7;
const int BIN_COUNT = SAMPLE_COUNT - 1;
const int CALIBRATION_READINGS = 12;

const int SENSOR_ERROR = -2;

const uint32_t CALIBRATION_SIGNATURE = 0x4D4D5301UL;
const uint8_t SAVED_MARKER = 0xA5;

const uint32_t BIN_SIGNATURE = 0x42494E31UL;
const int BIN_EEPROM_ADDRESS = 256;

const uint32_t RANGE_SIGNATURE = 0x524E4731UL;
const int RANGE_EEPROM_ADDRESS = 320;

float sliderAngle = SLIDER_MIN;

float chuteAngle =
    (DEFAULT_CHUTE_MIN + DEFAULT_CHUTE_MAX) / 2.0f;

Adafruit_TCS34725 sensor(
    TCS34725_INTEGRATIONTIME_24MS,
    TCS34725_GAIN_4X
);

struct ColorSample {
  float red;
  float green;
  float blue;
  float clear;
};

struct CalibrationData {
  uint32_t signature;
  float sensorAngle;
  ColorSample references[SAMPLE_COUNT];
  float limits[SAMPLE_COUNT];  // EEPROM layout compatibility.
  uint32_t checksum;
};

struct BinPositions {
  uint32_t signature;
  float angles[BIN_COUNT];
  uint32_t checksum;
};

struct ChuteRange {
  uint32_t signature;
  float minimum;
  float maximum;
  uint32_t checksum;
};

static_assert(
    1 + sizeof(CalibrationData) <= BIN_EEPROM_ADDRESS,
    "Color calibration overlaps bin storage"
);

static_assert(
    BIN_EEPROM_ADDRESS + 1 + sizeof(BinPositions)
        <= RANGE_EEPROM_ADDRESS,
    "Bin positions overlap range storage"
);

static_assert(
    RANGE_EEPROM_ADDRESS + 1 + sizeof(ChuteRange) <= 1024,
    "Chute range exceeds Uno EEPROM"
);

CalibrationData calibration;
BinPositions binPositions;
ChuteRange chuteRange;

ColorSample readColor(int readings);
float colorDistance(const ColorSample &a, const ColorSample &b);
int classifyColor(const ColorSample &sample);

uint32_t dataChecksum(const void *data, size_t length) {
  const uint8_t *bytes =
      static_cast<const uint8_t *>(data);

  uint32_t hash = 2166136261UL;

  for (size_t i = 0; i < length; i++) {
    hash ^= bytes[i];
    hash *= 16777619UL;
  }

  return hash;
}

uint32_t calibrationChecksum() {
  return dataChecksum(
      &calibration,
      offsetof(CalibrationData, checksum)
  );
}

uint32_t binPositionsChecksum() {
  return dataChecksum(
      &binPositions,
      offsetof(BinPositions, checksum)
  );
}

uint32_t chuteRangeChecksum() {
  return dataChecksum(
      &chuteRange,
      offsetof(ChuteRange, checksum)
  );
}

bool loadChuteRange() {
  if (EEPROM.read(RANGE_EEPROM_ADDRESS) != SAVED_MARKER) {
    return false;
  }

  EEPROM.get(RANGE_EEPROM_ADDRESS + 1, chuteRange);

  return chuteRange.signature == RANGE_SIGNATURE &&
         chuteRange.checksum == chuteRangeChecksum() &&
         isfinite(chuteRange.minimum) &&
         isfinite(chuteRange.maximum) &&
         chuteRange.minimum >= SERVO_MIN_ANGLE &&
         chuteRange.maximum <= SERVO_MAX_ANGLE &&
         chuteRange.minimum < chuteRange.maximum;
}

void saveChuteRange() {
  chuteRange.signature = RANGE_SIGNATURE;
  chuteRange.checksum = chuteRangeChecksum();

  EEPROM.update(RANGE_EEPROM_ADDRESS, 0);
  EEPROM.put(RANGE_EEPROM_ADDRESS + 1, chuteRange);
  EEPROM.update(RANGE_EEPROM_ADDRESS, SAVED_MARKER);
}

void defaultBinPositions() {
  binPositions = {};

  float boxWidth =
      (chuteRange.maximum - chuteRange.minimum) / BIN_COUNT;

  for (int bin = 0; bin < BIN_COUNT; bin++) {
    binPositions.angles[bin] =
        chuteRange.minimum + (bin + 0.5f) * boxWidth;
  }
}

bool loadBinPositions() {
  if (EEPROM.read(BIN_EEPROM_ADDRESS) != SAVED_MARKER) {
    return false;
  }

  EEPROM.get(BIN_EEPROM_ADDRESS + 1, binPositions);

  if (binPositions.signature != BIN_SIGNATURE ||
      binPositions.checksum != binPositionsChecksum()) {
    return false;
  }

  for (int bin = 0; bin < BIN_COUNT; bin++) {
    float angle = binPositions.angles[bin];

    if (!isfinite(angle) ||
        angle < SERVO_MIN_ANGLE ||
        angle > SERVO_MAX_ANGLE) {
      return false;
    }
  }

  return true;
}

void saveBinPositions() {
  binPositions.signature = BIN_SIGNATURE;
  binPositions.checksum = binPositionsChecksum();

  EEPROM.update(BIN_EEPROM_ADDRESS, 0);
  EEPROM.put(BIN_EEPROM_ADDRESS + 1, binPositions);
  EEPROM.update(BIN_EEPROM_ADDRESS, SAVED_MARKER);
}

bool loadCalibration() {
  if (EEPROM.read(0) != SAVED_MARKER) {
    return false;
  }

  EEPROM.get(1, calibration);

  return calibration.signature == CALIBRATION_SIGNATURE &&
         calibration.sensorAngle == SENSOR_ANGLE &&
         calibration.checksum == calibrationChecksum();
}

void saveCalibration() {
  calibration.signature = CALIBRATION_SIGNATURE;
  calibration.sensorAngle = SENSOR_ANGLE;
  calibration.checksum = calibrationChecksum();

  EEPROM.update(0, 0);
  EEPROM.put(1, calibration);
  EEPROM.update(0, SAVED_MARKER);
}

void setAngle(Servo &servo, float angle) {
  angle = constrain(
      angle,
      SERVO_MIN_ANGLE,
      SERVO_MAX_ANGLE
  );

  int pulseUs =
      MIN_PULSE_WIDTH +
      (MAX_PULSE_WIDTH - MIN_PULSE_WIDTH) *
      (angle / 180.0f) + 0.5f;

  servo.writeMicroseconds(pulseUs);

  if (&servo == &chute) {
    chuteAngle = angle;
  }
}

void printChuteAngle() {
  Serial.print(F("D9 = "));
  Serial.print(chuteAngle, 2);
  Serial.println(F(" degrees"));
}

void printBinPositions() {
  printChuteAngle();

  Serial.print(F("Saved minimum = "));
  Serial.println(chuteRange.minimum, 2);

  Serial.print(F("Saved maximum = "));
  Serial.println(chuteRange.maximum, 2);

  for (int bin = 0; bin < BIN_COUNT; bin++) {
    Serial.print(F("Bin "));
    Serial.print(bin + 1);
    Serial.print(F(" "));
    Serial.print(colors[bin + 1]);
    Serial.print(F(" = "));
    Serial.println(binPositions.angles[bin], 2);
  }
}

void cycleBinPositions() {
  const unsigned long binHoldMs = 3000;
  int bin = 0;
  Serial.println(F("Bin test running. Send X to stop."));

  while (true) {
    setAngle(chute, binPositions.angles[bin]);
    Serial.print(F("Testing "));
    Serial.print(colors[bin + 1]);
    Serial.print(F(" at "));
    Serial.println(chuteAngle, 2);

    unsigned long started = millis();
    while (millis() - started < binHoldMs) {
      int command = Serial.read();
      if (command == 'X' || command == 'x') {
        Serial.println(F("Bin test stopped. Back in bin setup."));
        return;
      }
    }

    bin = (bin + 1) % BIN_COUNT;
  }
}

bool handleBinCommand(char *command, ChuteRange &pendingRange) {
  while (isspace(static_cast<unsigned char>(*command))) {
    command++;
  }

  char *end = command + strlen(command);

  while (end > command &&
         isspace(static_cast<unsigned char>(end[-1]))) {
    *--end = '\0';
  }

  if (*command == '\0') {
    return false;
  }

  char action =
      toupper(static_cast<unsigned char>(command[0]));

  if (command[1] == '\0') {
    if (action == 'X') {
      if (pendingRange.minimum >= pendingRange.maximum) {
        Serial.println(
            F("Pending range is invalid. Using the last saved range.")
        );
      }

      return true;
    }

    if (action == 'T') {
      cycleBinPositions();
      return false;
    }

    if (action == 'P') {
      printBinPositions();
      return false;
    }

    if (action == '+' || action == '-') {
      float step = action == '+' ? 3.0f : -3.0f;

      setAngle(chute, chuteAngle + step);
      printChuteAngle();

      return false;
    }

    if (action == 'L' || action == 'H') {
      if (action == 'L') {
        pendingRange.minimum = chuteAngle;
        Serial.print(F("Minimum marked at "));
      } else {
        pendingRange.maximum = chuteAngle;
        Serial.print(F("Maximum marked at "));
      }

      Serial.println(chuteAngle, 2);

      if (pendingRange.minimum < pendingRange.maximum) {
        chuteRange = pendingRange;
        saveChuteRange();
        Serial.println(F("Range saved."));
      } else {
        Serial.println(
            F("Mark the other endpoint so minimum is below maximum.")
        );
      }

      return false;
    }

    if (action >= '1' && action <= '6') {
      int bin = action - '1';

      binPositions.angles[bin] = chuteAngle;
      saveBinPositions();

      Serial.print(F("Saved bin "));
      Serial.print(bin + 1);
      Serial.print(F(" "));
      Serial.print(colors[bin + 1]);
      Serial.print(F(" at "));
      Serial.println(chuteAngle, 2);

      return false;
    }
  }

  if (action == 'A') {
    char *numberEnd;
    float angle = strtod(command + 1, &numberEnd);

    if (numberEnd == command + 1 ||
        *numberEnd != '\0' ||
        !isfinite(angle)) {
      Serial.println(F("Enter an angle, for example A130"));
      return false;
    }

    setAngle(chute, angle);
    printChuteAngle();

    return false;
  }

  Serial.println(F("Use +, -, Aangle, L, H, 1-6, P, T, or X."));
  return false;
}

void manualBinSetup() {
  Serial.println(
      F("Bin setup. Select New Line in Serial Monitor.")
  );
  Serial.println(
      F("+/- jog 3 degrees across the 0-180 degree command range.")
  );
  Serial.println(
      F("A130 moves to an angle; L marks minimum; H marks maximum.")
  );
  Serial.println(
      F("1-6 save angles; P lists bins; T loops through bins; X exits.")
  );

  printBinPositions();

  ChuteRange pendingRange = chuteRange;

  char command[24];
  uint8_t length = 0;
  bool overflow = false;

  while (true) {
    if (!Serial.available()) {
      continue;
    }

    char input = Serial.read();

    if (input == '\r') {
      continue;
    }

    if (input == '\n') {
      command[length] = '\0';

      if (overflow) {
        Serial.println(F("Command too long. Try again."));
      } else if (handleBinCommand(command, pendingRange)) {
        return;
      }

      length = 0;
      overflow = false;
    } else if (length < sizeof(command) - 1) {
      command[length++] = input;
    } else {
      overflow = true;
    }
  }
}

void moveSlider(float targetAngle) {
  setAngle(slider, sliderAngle);

  while (sliderAngle != targetAngle) {
    float step = SLIDER_STEP;

    if (sliderAngle >= SLOW_START_ANGLE) {
      step *= SLOW_SPEED_FACTOR;
    }

    float difference = targetAngle - sliderAngle;

    if (fabsf(difference) <= step) {
      sliderAngle = targetAngle;
    } else {
      sliderAngle += difference > 0.0f ? step : -step;
    }

    setAngle(slider, sliderAngle);

    // This interval sets movement speed.
    delay(SLIDER_STEP_MS);
  }
}

void moveSampleToSensor() {
  moveSlider(SLIDER_MIN);

  // Give each short move time to reach the servo before reversing.
  for (int shake = 0; shake < PICKUP_SHAKE_COUNT; shake++) {
    setAngle(slider, SLIDER_MIN + PICKUP_SHAKE_TRAVEL);
    delay(PICKUP_SHAKE_HALF_CYCLE_MS);
    setAngle(slider, SLIDER_MIN);
    delay(PICKUP_SHAKE_HALF_CYCLE_MS);
  }

  moveSlider(SENSOR_ANGLE);
}

void returnSlowly() {
  moveSlider(SLIDER_MIN);
}

void dropSample(int color) {
  if (color > 0) {
    float targetAngle = binPositions.angles[color - 1];
    if (chuteAngle > targetAngle && targetAngle > SERVO_MIN_ANGLE) {
      // Finish decreasing moves by approaching the bin from below.
      float approachAngle = max(
          SERVO_MIN_ANGLE, targetAngle - CHUTE_APPROACH_TRAVEL
      );
      setAngle(chute, approachAngle);
      delay(CHUTE_APPROACH_SETTLE_MS);
    }

    bool changingBins = chuteAngle != targetAngle;
    setAngle(chute, targetAngle);
    if (changingBins) {
      delay(CHUTE_SETTLE_MS);
    }

    Serial.print(F("Drop "));
    Serial.print(colors[color]);
    Serial.print(F(" at D9 "));
    Serial.println(chuteAngle, 2);
  }

  moveSlider(SLIDER_DROP_ANGLE);
  delay(DROP_HOLD_MS);
}

ColorSample readColor(int readings) {
  ColorSample sample = {};
  Wire.clearWireTimeoutFlag();

  for (int i = 0; i < readings; i++) {
    uint16_t red, green, blue, clear;

    sensor.getRawData(&red, &green, &blue, &clear);

    sample.red += red;
    sample.green += green;
    sample.blue += blue;
    sample.clear += clear;
  }

  float total = sample.red + sample.green + sample.blue;

  if (total > 0) {
    sample.red /= total;
    sample.green /= total;
    sample.blue /= total;
  }

  sample.clear /= readings;
  return sample;
}

float colorDistance(const ColorSample &a, const ColorSample &b) {
  float red = a.red - b.red;
  float green = a.green - b.green;
  float blue = a.blue - b.blue;

  float brightness =
      (a.clear - b.clear) /
      (a.clear + b.clear + 1.0f);

  return red * red +
         green * green +
         blue * blue +
         0.15f * brightness * brightness;
}

bool readCalibrationReference(ColorSample &average) {
  for (int i = 0; i < CALIBRATION_READINGS; i++) {
    ColorSample sample = readColor(3);

    if (Wire.getWireTimeoutFlag()) {
      return false;
    }

    average.red += sample.red / CALIBRATION_READINGS;
    average.green += sample.green / CALIBRATION_READINGS;
    average.blue += sample.blue / CALIBRATION_READINGS;
    average.clear += sample.clear / CALIBRATION_READINGS;
  }

  return true;
}

bool calibrationRetryRequested() {
  while (Serial.available()) {
    int command = Serial.peek();
    if (command == 'N' || command == 'n') {
      Serial.read();
      return true;
    }
    if (command != '\r' && command != '\n') {
      break;
    }
    Serial.read();
  }

  return false;
}

int waitForCalibrationColor(int firstColor, int lastColor, int previousColor,
                            const bool calibrated[], bool canCancel) {
  Serial.println(F("Colors still needed"));
  for (int color = firstColor; color <= lastColor; color++) {
    if (!calibrated[color]) {
      Serial.print(color);
      Serial.print(F(" "));
      Serial.println(colors[color]);
    }
  }

  Serial.println(F("Load one sample and send its number to start pickup."));
  if (firstColor == 0 && !calibrated[0]) {
    Serial.println(F("Leave the pickup empty for 0."));
  }
  if (previousColor >= 0) {
    Serial.print(F("N retries pickup for "));
    Serial.println(colors[previousColor]);
  }

  while (true) {
    int command = Serial.read();
    if (command == 'B' || command == 'b') {
      manualBinSetup();
    }
    if (canCancel && (command == 'X' || command == 'x')) {
      return -1;
    }
    if (previousColor >= 0 && (command == 'N' || command == 'n')) {
      return previousColor;
    }
    int color = command - '0';
    if (color >= firstColor && color <= lastColor) {
      return color;
    }
  }
}

void calibrate(int firstColor, int lastColor) {
  bool calibrated[SAMPLE_COUNT] = {};
  int remaining = lastColor - firstColor + 1;
  int previousColor = -1;
  const bool redOrangeOnly = firstColor == 1 && lastColor == 2;

  Serial.println(F("Calibration. B opens bin setup."));
  if (redOrangeOnly) {
    Serial.println(F("X cancels red and orange calibration at pickup."));
  }

  while (remaining > 0) {
    int color = waitForCalibrationColor(
        firstColor, lastColor, previousColor, calibrated, redOrangeOnly
    );
    if (color < 0) {
      loadCalibration();
      Serial.println(F("Red and orange calibration canceled."));
      return;
    }
    previousColor = color;

    ColorSample reference;
    bool captured;
    bool retry;
    do {
      moveSampleToSensor();
      Serial.print(F("At sensor. Reading "));
      Serial.print(colors[color]);
      Serial.println(F(". Send N to retry pickup."));
      reference = {};
      captured = readCalibrationReference(reference);
      retry = calibrationRetryRequested();
    } while (retry);

    if (!captured) {
      Serial.println(F("Sensor timeout. Check wiring and retry pickup."));
      returnSlowly();
      continue;
    }

    calibration.references[color] = reference;
    calibration.limits[color] = 0;
    if (!calibrated[color]) {
      calibrated[color] = true;
      remaining--;
    }

    Serial.print(F("Calibrated: "));
    Serial.println(colors[color]);

    dropSample(color);
    returnSlowly();
  }

  saveCalibration();
  Serial.println(F("Calibration saved."));
}

int classifyColor(const ColorSample &sample) {
  int bestColor = 0;

  float bestDistance =
      colorDistance(sample, calibration.references[0]);

  for (int color = 1; color < SAMPLE_COUNT; color++) {
    float distance =
        colorDistance(sample, calibration.references[color]);

    if (distance < bestDistance) {
      bestDistance = distance;
      bestColor = color;
    }
  }

  return bestColor;
}

int detectColor() {
  ColorSample sample = readColor(15);

  if (Wire.getWireTimeoutFlag()) {
    return SENSOR_ERROR;
  }

  return classifyColor(sample);
}

void setup() {
  Serial.begin(115200);

  Wire.begin();
  Wire.setWireTimeout(25000, true);

  chute.attach(CHUTE_PIN);

  if (!loadChuteRange()) {
    chuteRange = {};
    chuteRange.minimum = DEFAULT_CHUTE_MIN;
    chuteRange.maximum = DEFAULT_CHUTE_MAX;
  }

  if (!loadBinPositions()) {
    defaultBinPositions();
  }

  setAngle(
      chute,
      (chuteRange.minimum + chuteRange.maximum) / 2.0f
  );

  if (!sensor.begin(0x29)) {
    Serial.println(F("Sensor error at startup. B opens bin setup."));
    while (true) {
      int command = Serial.read();
      if (command == 'B' || command == 'b') {
        manualBinSetup();
        Serial.println(F("Sorting paused. Check the sensor, then reset."));
      }
    }
  }

  slider.attach(SLIDER_PIN);
  moveSlider(SLIDER_MIN);

  if (!loadCalibration()) {
    calibrate(0, SAMPLE_COUNT - 1);
  }
}

void loop() {
  while (Serial.available()) {
    int command = Serial.read();

    if (command == 'B' || command == 'b') {
      manualBinSetup();
      return;
    }

    if (command == 'C' || command == 'c') {
      calibrate(0, SAMPLE_COUNT - 1);
      return;
    }

    if (command == 'R' || command == 'r') {
      calibrate(1, 2);
      return;
    }
  }

  moveSampleToSensor();

  int color = detectColor();

  if (color == SENSOR_ERROR) {
    Serial.println(F("Sensor error"));
  } else {
    Serial.println(colors[color]);

    if (color > 0) {
      dropSample(color);
    }
  }

  returnSlowly();
}
