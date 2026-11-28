#include <Wire.h>
#include <BleMouse.h>
#include <Preferences.h>
#include <cmath>

BleMouse bleMouse("Jedi Mouse", "ESP32", 100);
Preferences preferences;

const byte MPU_ADDRESS = 0x68;

const int CALIBRATION_SAMPLES = 500;
const int GESTURE_SAMPLES = 250;
const int ACCEL_TRAINING_SAMPLES = 50;

const float GYRO_SCALE = 131.0f;
const float ACCEL_SCALE = 16384.0f;

const float SENSITIVITY_X = 60.0f;
const float SENSITIVITY_Y = 54.0f;

const float FILTER_ALPHA = 0.25f;
const float ACCEL_FILTER_ALPHA = 0.35f;

const float MIN_DEADZONE = 0.8f;
const float NOISE_MULTIPLIER = 3.0f;

const float MAX_GYRO_SPEED = 180.0f;
const float MIN_TRAINING_SIGNAL = 3.0f;

const float GRAVITY_ALPHA = 0.015f;
const float ACCEL_DEADZONE = 0.025f;
const float ACCEL_TO_GYRO_GAIN = 35.0f;
const float MAX_ACCEL_ASSIST = 20.0f;
const float MIN_ACCEL_TRAINING_SIGNAL = 0.015f;

struct SensorData {
    float accel[3];
    float gyro[3];
};

float gyroOffset[3] = {0, 0, 0};
float gyroNoise[3] = {0, 0, 0};

float gravity[3] = {0, 0, 1};

float horizontalAxis[3] = {0, 0, 0};
float verticalAxis[3] = {0, 0, 0};

float accelHorizontalAxis[3] = {0, 0, 0};
float accelVerticalAxis[3] = {0, 0, 0};

bool accelTrainingEnabled = false;

float filteredX = 0;
float filteredY = 0;

float filteredAccelX = 0;
float filteredAccelY = 0;

float mouseXAccumulator = 0;
float mouseYAccumulator = 0;

unsigned long previousTime = 0;
unsigned long lastDebugTime = 0;

int16_t readInt16() {
    byte highByte = Wire.read();
    byte lowByte = Wire.read();

    return (int16_t)((highByte << 8) | lowByte);
}

bool readSensor(SensorData& data) {
    Wire.beginTransmission(MPU_ADDRESS);
    Wire.write(0x3B);

    if (Wire.endTransmission(false) != 0) {
        return false;
    }

    if (Wire.requestFrom(MPU_ADDRESS, (byte)14) != 14) {
        return false;
    }

    int16_t rawAccelX = readInt16();
    int16_t rawAccelY = readInt16();
    int16_t rawAccelZ = readInt16();

    readInt16();

    int16_t rawGyroX = readInt16();
    int16_t rawGyroY = readInt16();
    int16_t rawGyroZ = readInt16();

    data.accel[0] = rawAccelX / ACCEL_SCALE;
    data.accel[1] = rawAccelY / ACCEL_SCALE;
    data.accel[2] = rawAccelZ / ACCEL_SCALE;

    data.gyro[0] = rawGyroX / GYRO_SCALE;
    data.gyro[1] = rawGyroY / GYRO_SCALE;
    data.gyro[2] = rawGyroZ / GYRO_SCALE;

    return true;
}

float dotProduct(const float a[3], const float b[3]) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

float vectorLength(const float v[3]) {
    return sqrt(dotProduct(v, v));
}

void normalizeVector(float v[3]) {
    float length = vectorLength(v);

    if (length < 0.0001f) {
        return;
    }

    for (int i = 0; i < 3; i++) {
        v[i] /= length;
    }
}

void waitForEnter() {
    while (Serial.available()) {
        Serial.read();
    }

    while (!Serial.available()) {
        delay(10);
    }

    while (Serial.available()) {
        Serial.read();
    }
}

bool calibrateSensors() {
    Serial.println();
    Serial.println("SENSOR CALIBRATION");
    Serial.println("Keep MPU6050 completely still!");

    float gyroSum[3] = {0, 0, 0};
    float gyroSumSquares[3] = {0, 0, 0};

    float accelSum[3] = {0, 0, 0};

    int validSamples = 0;

    for (int i = 0; i < CALIBRATION_SAMPLES; i++) {
        SensorData data;

        if (readSensor(data)) {
            for (int axis = 0; axis < 3; axis++) {
                gyroSum[axis] += data.gyro[axis];
                gyroSumSquares[axis] += data.gyro[axis] * data.gyro[axis];

                accelSum[axis] += data.accel[axis];
            }

            validSamples++;
        }

        delay(10);
    }

    if (validSamples < CALIBRATION_SAMPLES * 0.9f) {
        Serial.println("Calibration failed!");
        return false;
    }

    for (int axis = 0; axis < 3; axis++) {
        gyroOffset[axis] = gyroSum[axis] / validSamples;

        float variance = gyroSumSquares[axis] / validSamples
                       - gyroOffset[axis] * gyroOffset[axis];

        gyroNoise[axis] = sqrt(fmax(variance, 0.0f));

        gravity[axis] = accelSum[axis] / validSamples;
    }

    Serial.println("Gyroscope calibrated!");
    Serial.println("Accelerometer reference established!");

    Serial.print("Gravity: ");
    Serial.print(gravity[0], 3);
    Serial.print(" ");
    Serial.print(gravity[1], 3);
    Serial.print(" ");
    Serial.println(gravity[2], 3);

    return true;
}

bool readProcessedSensor(float gyro[3], float linearAccel[3]) {
    SensorData data;

    if (!readSensor(data)) {
        return false;
    }

    for (int i = 0; i < 3; i++) {
        gyro[i] = data.gyro[i] - gyroOffset[i];

        gyro[i] = constrain(
            gyro[i],
            -MAX_GYRO_SPEED,
            MAX_GYRO_SPEED
        );

        linearAccel[i] = data.accel[i] - gravity[i];

        gravity[i] += GRAVITY_ALPHA * (data.accel[i] - gravity[i]);
    }

    return true;
}

bool saveTraining() {
    preferences.begin("jedi-mouse", false);

    bool success = true;

    success &= preferences.putBytes(
        "horizontal",
        horizontalAxis,
        sizeof(horizontalAxis)
    ) == sizeof(horizontalAxis);

    success &= preferences.putBytes(
        "vertical",
        verticalAxis,
        sizeof(verticalAxis)
    ) == sizeof(verticalAxis);

    success &= preferences.putBytes(
        "accelH",
        accelHorizontalAxis,
        sizeof(accelHorizontalAxis)
    ) == sizeof(accelHorizontalAxis);

    success &= preferences.putBytes(
        "accelV",
        accelVerticalAxis,
        sizeof(accelVerticalAxis)
    ) == sizeof(accelVerticalAxis);

    success &= preferences.putBool(
        "accelEnabled",
        accelTrainingEnabled
    );

    success &= preferences.putInt("version", 9) == 4;

    preferences.putBool("trained", success);

    preferences.end();

    Serial.println(success ? "Training saved!" : "Save failed!");

    return success;
}

bool loadTraining() {
    preferences.begin("jedi-mouse", true);

    bool trained = preferences.getBool("trained", false);
    int version = preferences.getInt("version", 0);

    if (!trained || version != 9) {
        preferences.end();
        return false;
    }

    size_t h = preferences.getBytes(
        "horizontal",
        horizontalAxis,
        sizeof(horizontalAxis)
    );

    size_t v = preferences.getBytes(
        "vertical",
        verticalAxis,
        sizeof(verticalAxis)
    );

    size_t ah = preferences.getBytes(
        "accelH",
        accelHorizontalAxis,
        sizeof(accelHorizontalAxis)
    );

    size_t av = preferences.getBytes(
        "accelV",
        accelVerticalAxis,
        sizeof(accelVerticalAxis)
    );

    accelTrainingEnabled = preferences.getBool("accelEnabled", false);

    preferences.end();

    if (h != sizeof(horizontalAxis) || v != sizeof(verticalAxis)) {
        return false;
    }

    if (fabs(vectorLength(horizontalAxis) - 1.0f) > 0.05f ||
        fabs(vectorLength(verticalAxis) - 1.0f) > 0.05f ||
        fabs(dotProduct(horizontalAxis, verticalAxis)) > 0.05f) {
        return false;
    }

    if (accelTrainingEnabled) {
        if (ah != sizeof(accelHorizontalAxis) ||
            av != sizeof(accelVerticalAxis) ||
            fabs(vectorLength(accelHorizontalAxis) - 1.0f) > 0.05f ||
            fabs(vectorLength(accelVerticalAxis) - 1.0f) > 0.05f ||
            fabs(dotProduct(accelHorizontalAxis, accelVerticalAxis)) > 0.05f) {
            accelTrainingEnabled = false;
        }
    }

    Serial.println("V9 training loaded!");

    Serial.print("Accelerometer training: ");
    Serial.println(accelTrainingEnabled ? "ENABLED" : "DISABLED");

    return true;
}

bool collectGesture(
    const char* name,
    float gyroResult[3],
    float accelResult[3]
) {
    Serial.println();
    Serial.print("Prepare to move: ");
    Serial.println(name);
    Serial.println("Press ENTER and immediately move.");

    waitForEnter();

    float gyroSum[3] = {0, 0, 0};
    float accelSum[3] = {0, 0, 0};

    int validSamples = 0;
    int accelSamples = 0;

    for (int i = 0; i < GESTURE_SAMPLES; i++) {
        float gyro[3];
        float linearAccel[3];

        if (readProcessedSensor(gyro, linearAccel)) {
            for (int axis = 0; axis < 3; axis++) {
                gyroSum[axis] += gyro[axis];

                if (i < ACCEL_TRAINING_SAMPLES) {
                    accelSum[axis] += linearAccel[axis];
                }
            }

            if (i < ACCEL_TRAINING_SAMPLES) {
                accelSamples++;
            }

            validSamples++;
        }

        delay(10);
    }

    if (validSamples < GESTURE_SAMPLES * 0.9f ||
        accelSamples < ACCEL_TRAINING_SAMPLES * 0.9f) {
        return false;
    }

    for (int axis = 0; axis < 3; axis++) {
        gyroResult[axis] = gyroSum[axis] / validSamples;
        accelResult[axis] = accelSum[axis] / accelSamples;
    }

    Serial.print("GYRO: ");
    Serial.print(gyroResult[0], 3);
    Serial.print(" ");
    Serial.print(gyroResult[1], 3);
    Serial.print(" ");
    Serial.println(gyroResult[2], 3);

    Serial.print("ACCEL: ");
    Serial.print(accelResult[0], 4);
    Serial.print(" ");
    Serial.print(accelResult[1], 4);
    Serial.print(" ");
    Serial.println(accelResult[2], 4);

    return true;
}

bool trainGyroscopeAxes(
    const float right[3],
    const float left[3],
    const float up[3],
    const float down[3]
) {
    for (int i = 0; i < 3; i++) {
        horizontalAxis[i] = right[i] - left[i];
        verticalAxis[i] = up[i] - down[i];
    }

    if (vectorLength(horizontalAxis) < MIN_TRAINING_SIGNAL ||
        vectorLength(verticalAxis) < MIN_TRAINING_SIGNAL) {
        Serial.println("Gyroscope training signal too weak!");
        return false;
    }

    normalizeVector(horizontalAxis);

    float projection = dotProduct(verticalAxis, horizontalAxis);

    for (int i = 0; i < 3; i++) {
        verticalAxis[i] -= projection * horizontalAxis[i];
    }

    if (vectorLength(verticalAxis) < MIN_TRAINING_SIGNAL) {
        Serial.println("Gyroscope training axes too similar!");
        return false;
    }

    normalizeVector(verticalAxis);

    return true;
}

bool trainAccelerometerAxes(
    const float right[3],
    const float left[3],
    const float up[3],
    const float down[3]
) {
    for (int i = 0; i < 3; i++) {
        accelHorizontalAxis[i] = right[i] - left[i];
        accelVerticalAxis[i] = up[i] - down[i];
    }

    if (vectorLength(accelHorizontalAxis) < MIN_ACCEL_TRAINING_SIGNAL ||
        vectorLength(accelVerticalAxis) < MIN_ACCEL_TRAINING_SIGNAL) {
        Serial.println("Accelerometer training signal too weak.");
        return false;
    }

    normalizeVector(accelHorizontalAxis);

    float projection = dotProduct(
        accelVerticalAxis,
        accelHorizontalAxis
    );

    for (int i = 0; i < 3; i++) {
        accelVerticalAxis[i] -= projection * accelHorizontalAxis[i];
    }

    if (vectorLength(accelVerticalAxis) < MIN_ACCEL_TRAINING_SIGNAL) {
        Serial.println("Accelerometer training axes too similar.");
        return false;
    }

    normalizeVector(accelVerticalAxis);

    return true;
}

bool trainMovementAxes() {
    float rightGyro[3], leftGyro[3], upGyro[3], downGyro[3];

    float rightAccel[3], leftAccel[3], upAccel[3], downAccel[3];

    Serial.println();
    Serial.println("V9 MOTION LEARNING");

    Serial.println("Move smoothly and continuously during each recording.");

    if (!collectGesture("RIGHT", rightGyro, rightAccel)) return false;
    if (!collectGesture("LEFT", leftGyro, leftAccel)) return false;
    if (!collectGesture("UP", upGyro, upAccel)) return false;
    if (!collectGesture("DOWN", downGyro, downAccel)) return false;

    if (!trainGyroscopeAxes(
        rightGyro,
        leftGyro,
        upGyro,
        downGyro
    )) {
        return false;
    }

    accelTrainingEnabled = trainAccelerometerAxes(
        rightAccel,
        leftAccel,
        upAccel,
        downAccel
    );

    Serial.println();
    Serial.println("GYROSCOPE TRAINING COMPLETE!");

    Serial.print("Horizontal: ");
    Serial.print(horizontalAxis[0], 3);
    Serial.print(" ");
    Serial.print(horizontalAxis[1], 3);
    Serial.print(" ");
    Serial.println(horizontalAxis[2], 3);

    Serial.print("Vertical: ");
    Serial.print(verticalAxis[0], 3);
    Serial.print(" ");
    Serial.print(verticalAxis[1], 3);
    Serial.print(" ");
    Serial.println(verticalAxis[2], 3);

    Serial.println();

    if (accelTrainingEnabled) {
        Serial.println("ACCELEROMETER TRAINING ENABLED!");
    } else {
        Serial.println("ACCELEROMETER ASSIST DISABLED.");
        Serial.println("Gyroscope control will still work.");
    }

    return saveTraining();
}

float removeDeadzone(float value, float deadzone) {
    float magnitude = fabs(value);

    if (magnitude <= deadzone) {
        return 0;
    }

    return copysign(magnitude - deadzone, value);
}

void resetMotionState() {
    filteredX = 0;
    filteredY = 0;

    filteredAccelX = 0;
    filteredAccelY = 0;

    mouseXAccumulator = 0;
    mouseYAccumulator = 0;

    previousTime = micros();
}

void setup() {
    Serial.begin(115200);

    Wire.begin(21, 22);
    Wire.setClock(400000);

    Wire.beginTransmission(MPU_ADDRESS);
    Wire.write(0x6B);
    Wire.write(0x00);
    Wire.endTransmission();

    Wire.beginTransmission(MPU_ADDRESS);
    Wire.write(0x1B);
    Wire.write(0x00);
    Wire.endTransmission();

    Wire.beginTransmission(MPU_ADDRESS);
    Wire.write(0x1C);
    Wire.write(0x00);
    Wire.endTransmission();

    Wire.beginTransmission(MPU_ADDRESS);
    Wire.write(0x1A);
    Wire.write(0x03);
    Wire.endTransmission();

    Wire.beginTransmission(MPU_ADDRESS);
    Wire.write(0x19);
    Wire.write(0x09);
    Wire.endTransmission();

    delay(200);

    if (!calibrateSensors()) {
        while (true) {
            delay(1000);
        }
    }

    if (!loadTraining()) {
        Serial.println();
        Serial.println("V9 TRAINING REQUIRED.");

        if (!trainMovementAxes()) {
            Serial.println("Training failed!");

            while (true) {
                delay(1000);
            }
        }
    }

    bleMouse.begin();

    resetMotionState();

    Serial.println();
    Serial.println("JEDI MOUSE V9 READY!");
    Serial.println("Send R to recalibrate and retrain.");
}

void loop() {
    if (Serial.available()) {
        char command = Serial.read();

        if (command == 'R' || command == 'r') {
            bleMouse.end();

            if (calibrateSensors() && trainMovementAxes()) {
                Serial.println("Retraining complete!");
            } else {
                Serial.println("Retraining failed!");
            }

            bleMouse.begin();

            resetMotionState();
        }
    }

    unsigned long currentTime = micros();

    float deltaTime = (currentTime - previousTime) / 1000000.0f;
    previousTime = currentTime;

    if (deltaTime <= 0 || deltaTime > 0.1f) {
        return;
    }

    float gyro[3];
    float linearAccel[3];

    if (!readProcessedSensor(gyro, linearAccel)) {
        return;
    }

    float horizontalSpeed = dotProduct(gyro, horizontalAxis);
    float verticalSpeed = dotProduct(gyro, verticalAxis);

    float accelSpeedX = 0;
    float accelSpeedY = 0;

    if (accelTrainingEnabled) {
        float accelX = dotProduct(linearAccel, accelHorizontalAxis);
        float accelY = dotProduct(linearAccel, accelVerticalAxis);

        accelX = removeDeadzone(accelX, ACCEL_DEADZONE);
        accelY = removeDeadzone(accelY, ACCEL_DEADZONE);

        accelSpeedX = constrain(
            accelX * ACCEL_TO_GYRO_GAIN,
            -MAX_ACCEL_ASSIST,
            MAX_ACCEL_ASSIST
        );

        accelSpeedY = constrain(
            accelY * ACCEL_TO_GYRO_GAIN,
            -MAX_ACCEL_ASSIST,
            MAX_ACCEL_ASSIST
        );
    }

    float combinedX = horizontalSpeed + accelSpeedX;
    float combinedY = verticalSpeed + accelSpeedY;

    if (millis() - lastDebugTime >= 100) {
        lastDebugTime = millis();

        Serial.print("GX: ");
        Serial.print(horizontalSpeed, 2);

        Serial.print(" | GY: ");
        Serial.print(verticalSpeed, 2);

        Serial.print(" | AX: ");
        Serial.print(accelSpeedX, 2);

        Serial.print(" | AY: ");
        Serial.print(accelSpeedY, 2);

        Serial.print(" | X: ");
        Serial.print(combinedX, 2);

        Serial.print(" | Y: ");
        Serial.println(combinedY, 2);
    }

    float noiseX = sqrt(
        horizontalAxis[0] * horizontalAxis[0] * gyroNoise[0] * gyroNoise[0] +
        horizontalAxis[1] * horizontalAxis[1] * gyroNoise[1] * gyroNoise[1] +
        horizontalAxis[2] * horizontalAxis[2] * gyroNoise[2] * gyroNoise[2]
    );

    float noiseY = sqrt(
        verticalAxis[0] * verticalAxis[0] * gyroNoise[0] * gyroNoise[0] +
        verticalAxis[1] * verticalAxis[1] * gyroNoise[1] * gyroNoise[1] +
        verticalAxis[2] * verticalAxis[2] * gyroNoise[2] * gyroNoise[2]
    );

    float deadzoneX = fmax(MIN_DEADZONE, noiseX * NOISE_MULTIPLIER);
    float deadzoneY = fmax(MIN_DEADZONE, noiseY * NOISE_MULTIPLIER);

    combinedX = removeDeadzone(combinedX, deadzoneX);
    combinedY = removeDeadzone(combinedY, deadzoneY);

    filteredX += FILTER_ALPHA * (combinedX - filteredX);
    filteredY += FILTER_ALPHA * (combinedY - filteredY);

    if (bleMouse.isConnected()) {
        mouseXAccumulator += filteredX * deltaTime * SENSITIVITY_X;
        mouseYAccumulator -= filteredY * deltaTime * SENSITIVITY_Y;

        int moveX = (int)mouseXAccumulator;
        int moveY = (int)mouseYAccumulator;

        mouseXAccumulator -= moveX;
        mouseYAccumulator -= moveY;

        moveX = constrain(moveX, -127, 127);
        moveY = constrain(moveY, -127, 127);

        if (moveX != 0 || moveY != 0) {
            bleMouse.move(moveX, moveY);
        }
    }

    delay(5);
}


