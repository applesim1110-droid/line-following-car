// --- Pins ---
// Ultrasonic
const int trigPin = A4;
const int echoPin = A3;

// Motors
#define MOTOR_A_EN 3    // Left Motor Speed (PWM)
#define MOTOR_A_IN1 A1
#define MOTOR_A_IN2 A2
#define MOTOR_B_EN 11   // Right Motor Speed (PWM)
#define MOTOR_B_IN1 12
#define MOTOR_B_IN2 13

// --- Variables ---
long duration;
int distance;

void setup() {
  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);

 pinMode(MOTOR_A_EN, OUTPUT);
  pinMode(MOTOR_A_IN1, OUTPUT);
  pinMode(MOTOR_A_IN2, OUTPUT);
  pinMode(MOTOR_B_EN, OUTPUT);
  pinMode(MOTOR_B_IN1, OUTPUT);
  pinMode(MOTOR_B_IN2, OUTPUT);
  Serial.begin(9600);  
}

void loop() {
  // --- Measure distance ---
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2); //HC-SR04 datasheet recommends a minimum LOW period (≥2 µs) before triggering.
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  duration = pulseIn(echoPin, HIGH); //how long (in microseconds) the pin stays HIGH or LOW.
  distance = duration * 0.034 / 2;

  Serial.print("Distance: ");
  Serial.print(distance);
  Serial.println(" cm");

  // --- Motor control ---
  if (distance < 30) {
    // Obstacle detected, stop motors
    digitalWrite(MOTOR_A_IN1, HIGH);
    digitalWrite(MOTOR_A_IN2, LOW);
    digitalWrite(MOTOR_B_IN1, HIGH);
    digitalWrite(MOTOR_B_IN2, LOW);
    analogWrite(MOTOR_A_EN, 160);
    analogWrite(MOTOR_B_EN, 160);
  } else {
    // Path clear, move forward
    digitalWrite(MOTOR_A_IN1, LOW);
    digitalWrite(MOTOR_A_IN2, HIGH);
    digitalWrite(MOTOR_B_IN1, HIGH);
    digitalWrite(MOTOR_B_IN2, LOW);
    analogWrite(MOTOR_A_EN, 100);
    analogWrite(MOTOR_B_EN, 100);
  }

  delay(100);
}
