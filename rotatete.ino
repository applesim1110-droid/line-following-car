#include <Wire.h>
#include <LiquidCrystal.h>

// --- Pins ---
#define MOTOR_A_EN 3    // Left Motor Speed (PWM)
#define MOTOR_A_IN1 A1
#define MOTOR_A_IN2 A2
#define MOTOR_B_EN 11   // Right Motor Speed (PWM)
#define MOTOR_B_IN1 12
#define MOTOR_B_IN2 13

// --- LCD ---
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// --- Settings ---
int baseSpeed = 255;
const int DESCEND_SPEED = 150;
const int RAMP_THRESHOLD = 7;
const int FLAT_THRESHOLD = 4;

// --- IMU Variables ---
const int MPU = 0x68;
float AccX, AccY, AccZ;
float GyroX, GyroY, GyroZ;
float accAngleY;
float pitch = 0.0;
float yaw = 0.0;
float GyroErrorY, GyroErrorZ;
float elapsedTime, currentTime, previousTime;
float PitchOffset = 0.0; // NEW: Variable to hold the initial offset angle

// --- State Machine ---
int robotState = 0; // 0: climbing, 1: wait top, 2: spin, 3: done
unsigned long stateTimer = 0;
double maxPitchReached = 0.0;

// --- Ramp Detection ---
bool onRampConfirmed = false;
unsigned long rampTimer = 0;

void setup() {
  Serial.begin(9600);
  Wire.begin();

  // Wake up MPU
  Wire.beginTransmission(MPU);
  Wire.write(0x6B); //address for the PWR_MGMT_1 (Power Management 1) register.
  Wire.write(0x00);// 3. Send '0' to the register to wake it up
  Wire.endTransmission(true);
/*Wire.write(registerAddress);
Wire.write(data1);  // goes into registerAddress
Wire.write(data2);  // goes into registerAddress + 1*/
  lcd.begin(16, 2);
  lcd.print("Calibrating...");

  pinMode(MOTOR_A_EN, OUTPUT);
  pinMode(MOTOR_A_IN1, OUTPUT);
  pinMode(MOTOR_A_IN2, OUTPUT);
  pinMode(MOTOR_B_EN, OUTPUT);
  pinMode(MOTOR_B_IN1, OUTPUT);
  pinMode(MOTOR_B_IN2, OUTPUT);

  stopMotors();
  calculate_IMU_error();
  delay(200);
  // --- NEW: Calculate and store pitch offset ---
  readIMU();
  accAngleY = atan(-AccX / sqrt(pow(AccY, 2) + pow(AccZ, 2))) * 180 / PI;
  PitchOffset = accAngleY; // Use the raw stable angle as the offset
  
  delay(500);
  lcd.clear();
  lcd.print("Go! Speed: 255");
  delay(1000);
  lcd.clear();
  currentTime = millis(); //gives the current “time” on the Arduino clock each time you call it.
}

void loop() {
  previousTime = currentTime;
  currentTime = millis();
  elapsedTime = (currentTime - previousTime) / 1000.0;

  readIMU();

  // Pitch calculation
  accAngleY = atan(-AccX / sqrt(pow(AccY, 2) + pow(AccZ, 2))) * 180 / PI; //Compute the robot’s tilt (pitch) along the Y-axis
  pitch = 0.96* (pitch + GyroY * elapsedTime) + 0.04 * (accAngleY - PitchOffset); //Tilts forward or backward
  yaw += GyroZ * elapsedTime; //Yaw is the rotation of an object around its vertical axis,z

  if (pitch > maxPitchReached) maxPitchReached = pitch;

  // LCD update
  static unsigned long lastLCD = 0; //A static variable remembers its value even after the function ends, does not reset to 0 in every loop
  if (millis() - lastLCD > 200) {
    lcd.setCursor(0, 0);
    lcd.print("Pitch: "); lcd.print(abs(pitch), 1);
    lcd.setCursor(0, 1);
    lcd.print("Max: "); lcd.print(abs(maxPitchReached), 1);
    lastLCD = millis();
  }

  // --- STATE MACHINE ---
  if (robotState == 0) { // climbing ramp
    setMotorSpeed('A', baseSpeed);
    setMotorSpeed('B', baseSpeed);

    // Ramp detection
    if (pitch > RAMP_THRESHOLD) {
      if (rampTimer == 0) rampTimer = millis();
      else if (millis() - rampTimer > 300) onRampConfirmed = true; //on ramp more tham 300ms
    } else rampTimer = 0;

    // Top reached
    if (onRampConfirmed && pitch < FLAT_THRESHOLD) {
      robotState = 1;
      stateTimer = millis();
      stopMotors();
    }
  }
  else if (robotState == 1) { // wait at top
    if (millis() - stateTimer > 4000) {
      robotState = 2;
      lcd.clear();
      lcd.print("SPINNING 360");
      stateTimer = yaw; // save starting yaw
    }
  }
  else if (robotState == 2) { // spin 360
    if (abs(yaw - (float)stateTimer) < 345.0) {
  setMotorSpeed('A', 150);
  setMotorSpeed('B', -150);
  }
  else {
  
  robotState = 3;
  stopMotors();
  
    }
  }
  else if (robotState == 3) { // DESCEND RAMP
    setMotorSpeed('A', DESCEND_SPEED);
    setMotorSpeed('B', DESCEND_SPEED);
    
    // Check for flat ground (pitch should be near 0 or slightly negative)
    // We check if pitch is less than 2 degrees (FLAT_THRESHOLD is 4)
    if (pitch < 2.0) { 
      if (pitch > -2.0) { // -2.0 to 0.0 indicates flat ground reached
      delay(500); 
      robotState = 4; // Done
      stopMotors();
      lcd.clear();
      lcd.print("DONE!");
    }
    }
  }
  else if (robotState == 4) { // FINAL STOP
    stopMotors();
  }
}

// --- MOTOR CONTROL ---
void setMotorSpeed(char motor, int speed) {
  int enPin, in1Pin, in2Pin;

  if (motor == 'A') { // LEFT motor (opposite)
    enPin = MOTOR_A_EN;
    in1Pin = MOTOR_A_IN1;
    in2Pin = MOTOR_A_IN2;

    if (speed >= 0) {       // Forward
      digitalWrite(in1Pin, LOW);
      digitalWrite(in2Pin, HIGH);
    } else {                // Backward
      digitalWrite(in1Pin, HIGH);
      digitalWrite(in2Pin, LOW);
      speed = -speed;  // make speed positive for analogWrite
    }
  } 
  else if (motor == 'B') { // RIGHT motor
    enPin = MOTOR_B_EN;
    in1Pin = MOTOR_B_IN1;
    in2Pin = MOTOR_B_IN2;

    if (speed >= 0) {       // Forward
      digitalWrite(in1Pin, HIGH);
      digitalWrite(in2Pin, LOW);
    } else {                // Backward
      digitalWrite(in1Pin, LOW);
      digitalWrite(in2Pin, HIGH);
      speed = -speed; // make speed positive for analogWrite
    }
  } 
  else return;

  analogWrite(enPin, speed);
}



void stopMotors() {
  digitalWrite(MOTOR_A_IN1, LOW);
  digitalWrite(MOTOR_A_IN2, LOW);
  digitalWrite(MOTOR_B_IN1, LOW);
  digitalWrite(MOTOR_B_IN2, LOW);
  analogWrite(MOTOR_A_EN, 0);
  analogWrite(MOTOR_B_EN, 0);
}

// --- IMU FUNCTIONS ---
void readIMU() {
  Wire.beginTransmission(MPU);
  Wire.write(0x3B); //High byte of X-axis acceleration, “I want to start reading from register 0x3B.”
  Wire.endTransmission(false); //Ends the “write” phase but does not release the I²C bus (false = no STOP), to read immediately from the sensor without breaking the communication.
  Wire.requestFrom(MPU, 14, true); //Requests 14 bytes of data from the MPU starting at register 0x3B.
  /*Why 14 bytes? Because the MPU-6050 stores:
Registers  Bytes
ACCEL_XOUT_H/L  2
ACCEL_YOUT_H/L  2
ACCEL_ZOUT_H/L  2
TEMP_OUT_H/L  2 (temperature)
GYRO_XOUT_H/L 2
GYRO_YOUT_H/L 2
GYRO_ZOUT_H/L 2
  */
  AccX = (Wire.read() << 8 | Wire.read()) / 16384.0; //high (8bits) ,low (8bits)byte x-axis ,combines high and low byte to get a 16-bit value.
  AccY = (Wire.read() << 8 | Wire.read()) / 16384.0; //high ,low byte y-axis
  AccZ = (Wire.read() << 8 | Wire.read()) / 16384.0; //high ,low byte z-axis

 /*Dividing by 16384.0 converts them into g (gravitational units) because the MPU is configured at ±2g range. 
 Raw max value=32767 maps to +2g
Raw min value=−32768 maps to −2𝑔
scale factor=32767/2=16384
AccX in g=16384/16384=1g
 */

  Wire.read(); Wire.read(); // skip temp

  GyroX = (Wire.read() << 8 | Wire.read()) / 131.0; /// 131.0 → converts raw gyro value to degrees per second (dps) according to MPU-6050 datasheet.
  GyroY = (Wire.read() << 8 | Wire.read()) / 131.0;
  GyroZ = (Wire.read() << 8 | Wire.read()) / 131.0;

  GyroY -= GyroErrorY;
  GyroZ -= GyroErrorZ; //remove bias error
}

void calculate_IMU_error() {  //to prevent small error of gyroscope, take average of 200 samples when stationary
  int i = 0;
  while (i < 200) {
    Wire.beginTransmission(MPU);
    Wire.write(0x43); //GYRO_XOUT_H
    Wire.endTransmission(false);
    Wire.requestFrom(MPU, 6, true);

    GyroY = (Wire.read() << 8 | Wire.read()) / 131.0;  
    GyroZ = (Wire.read() << 8 | Wire.read()) / 131.0;

    GyroErrorY += GyroY;
    GyroErrorZ += GyroZ;
    i++;
  }
  GyroErrorY /= 200;
  GyroErrorZ /= 200;
  //This value is later subtracted from gyro readings so the robot knows the true angular velocity.
}

/*Wire.beginTransmission(address); → start talking to the device at address.
Wire.write(data); → queue up the data you want to send.
Wire.endTransmission(); → actually sends all queued data over the I²C bus,makes the sensor receive your data.
Wire.endTransmission(stop) can take a true/false:
true (default) → send STOP after transmission (ends communication).
false → send repeated START instead (keeps the bus active for reading immediately after).

Wire.requestFrom() is used to ask a device on the I²C bus to send data to the Arduino.
Wire.requestFrom(device address, quantity, stop)
true sends a STOP at the end, false keeps bus active (repeated START)->read starting from the register you previously told it.
So if you then do Wire.requestFrom() after a STOP, the sensor may:
Start reading from the default register (usually 0x00), or
Send unexpected data instead of the register you wanted.( so need false)


Wire.read() reads one byte of data from receive buffer.
Call Wire.read() only after Wire.requestFrom().
If you call it before, there’s no data in the buffer → returns -1.

int16_t = type of 16-bit signed integer, exactly 16 bits
*/
