#include <Wire.h>
#include <AccelStepper.h>

// ------------------ PIN DEFINITIONS ------------------ //

// DRV8434 connections
#define SLEEP_PIN 2
#define STEP_PIN  3
#define DIR_PIN   4

// MPU6050 I2C address
#define MPU_ADDRESS 0x68

// ------------------ STEPPER MOTOR CONFIG ------------------ //

// NEMA 17 with STEP/DIR driver
AccelStepper reactionWheel(AccelStepper::DRIVER, STEP_PIN, DIR_PIN);

// motor specs
const int FULL_STEPS = 200;                          // 1.8 degrees per step, 200 steps per turn
const int MICROSTEPS = 4;

// motor speed limits
const float MAX_STEP_RATE = 800.0;                   // steps/second
const float MAX_ACCEL = 500.0;                       // steps/second^2

// change to -1 if motor direction is reversed
const int WHEEL_SIGN = 1;

// ------------------ PID CONTROLLER PARAMS ------------------ //

// initial tuning values
float Kp = 20.0;
float Ki = 0.0;
float Kd = 0.2;

// PID variables
float integralError = 0.0;
float prevError = 0.0;
const float INTEGRAL_LIMIT = 100.0;

// ------------------ MPU6050 CONFIG ------------------ //

// gyroscope full-scale range: +/- 1000 degrees/second
const float GYRO_SCALE = 32.8;

float gyroBias = 0.0;
float angularVelocity = 0.0;
float filteredRate = 0.0;

// LPF coefficient
const float FILTER_ALPHA = 0.20;

// ------------------ CONTROL VARIABLES ------------------ //

// desired angular velocity of rotating body
const float TARGET_RATE = 0.0;                          // degrees/second

// controller sampling interval
const unsigned long CONTROL_INTERVAL = 10000;           // microseconds

unsigned long prevControlTime = 0;
unsigned long prevPrintTime = 0;

// motor speed command
float motorSpeedCommand = 0.0;

// ------------------ SETUP ------------------ //

void setup() {

    Serial.begin(115200);

    // initialize I2C
    Wire.begin();

    // wake up MPU6050
    Wire.beginTransmission(MPU_ADDRESS);
    Wire.write(0x6B);
    Wire.write(0x00);
    Wire.endTransmission();

    // configure gyroscope to +/- 1000 degrees/second
    Wire.beginTransmission(MPU_ADDRESS);
    Wire.write(0x1B);
    Wire.write(0x10);
    Wire.endTransmission();

    // configure digital LPF
    Wire.beginTransmission(MPU_ADDRESS);
    Wire.write(0x1A);
    Wire.write(0x03);
    Wire.endTransmission();

    // keep motor driver asleep during calibration
    pinMode(SLEEP_PIN, OUTPUT);
    digitalWrite(SLEEP_PIN, LOW);

    // configure stepper motor
    reactionWheel.setMaxSpeed(MAX_STEP_RATE);
    reactionWheel.setMinPulseWidth(2);
    reactionWheel.setSpeed(0);

    // calibrate MPU6050
    calibrateGyroscope();

    // enable motor driver
    digitalWrite(SLEEP_PIN, HIGH);

    delay(10);

    prevControlTime = micros();

    Serial.println("Reaction Wheel PID Controller");
    Serial.println("Body Rate (deg/s), Motor Speed (steps/s)");

}

// ------------------ MAIN LOOP ------------------ //

void loop() {

    // continuously generate step pulses
    reactionWheel.runSpeed();

    unsigned long currTime = micros();

    // execute controller every 10 milliseconds
    if ((currTime - prevControlTime) >= CONTROL_INTERVAL) {

        float dt = (currTime - prevControlTime) / 1000000.0;

        prevControlTime = currTime;

        // 1. MEASURE ANGULAR VELOCITY
        float measuredRate;

        if (!readGyroscope(measuredRate)) {
            return;
        }

        angularVelocity = measuredRate;

        // 2. FILTER SENSOR MEASUREMENTS
        filteredRate += FILTER_ALPHA * (angularVelocity - filteredRate);

        // 3. CALCULATE PID ERROR
        float error = TARGET_RATE - filteredRate;

        // proportional, integral, and derivative terms
        float P = Kp * error;
        
        integralError += error * dt;

        integralError = constrain(integralError, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
        float I = Ki * integralError;

        float derivative = (error - prevError) / dt;
        float D = Kd * derivative;

        prevError = error;

        // 4. CALCULATE PID OUTPUT
        float pidOutput = P + I + D;

        // convert controller output into wheel acceleration -- reaction wheel torque opposes body's motion
        float desiredAccel = -WHEEL_SIGN * pidOutput;

        // limit motor accel
        desiredAccel = constrain(desiredAccel, -MAX_ACCEL, MAX_ACCEL);

        // 5. CALCULATE MOTOR SPEED
        motorSpeedCommand += desiredAccel * dt;

        // limit motor speed
        motorSpeedCommand = constrain(motorSpeedCommand, -MAX_STEP_RATE, MAX_STEP_RATE);

        // 6. SEND COMMAND TO STEPPER DRIVER
        reactionWheel.setSpeed(motorSpeedCommand);

        // 7. DISPLAY MEASUREMENTS
        if (currTime - prevPrintTime >= 100000) {
            prevPrintTime = currTime;
            Serial.print(filteredRate);
            Serial.print(", ");
            Serial.println(motorSpeedCommand);
        }
    }
}

// ------------------ READ MPU6050 GYROSCOPE ------------------ //

bool readGyroscope(float &rate) {

    Wire.beginTransmission(MPU_ADDRESS);
    Wire.write(0x47);                       // z-axis

    if (Wire.endTransmission(false) != 0) {
        return false;
    }

    if (Wire.requestFrom(MPU_ADDRESS, 2) != 2) {
        return false;
    }

    int16_t rawValue = (int16_t)((Wire.read() << 8) | Wire.read());

    // convert raw sensor reading into degrees/second
    rate = (rawValue - gyroBias) / GYRO_SCALE;

    return true;
}

// ------------------ GYROSCOPE CALIBRATION ------------------ //
void calibrateGyroscope() {
    const int SAMPLE_COUNT = 500;

    long total = 0;
    int validSamples = 0;

    Serial.println("Calibrating gyroscope...");
    Serial.println("Keep the body stationary...");

    for (int i = 0; i < SAMPLE_COUNT; i++) {
        Wire.beginTransmission(MPU_ADDRESS);
        Wire.write(0x47);

        if (Wire.endTransmission(false) == 0) {

            if (Wire.requestFrom(MPU_ADDRESS, 2) == 2) {

                int16_t rawValue = (int16_t)((Wire.read() << 8) | Wire.read());

                total += rawValue;
                validSamples++;
            }
        }

        delay(5);
    }

    if (validSamples > 0) {
        gyroBias = (float)total / validSamples;
    } else {
        Serial.println("ERROR: MPU6050 not detected.");
        while (true) {
            digitalWrite(SLEEP_PIN, LOW);
        }
    }

    Serial.print("Gyroscope bias: ");
    Serial.println(gyroBias);
    Serial.println("Calibration done.");
}