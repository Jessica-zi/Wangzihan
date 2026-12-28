// ==================== Pin Definitions (Modify according to actual motor wiring) ====================
const int trigPin = A5;
const int echoPin = A4;

// L298N motor driver pins (avoid D3/D4 and D10/D11)
const int ENA = 11;   // PWM speed control for left motor
const int IN1 = 12;   // Direction 1 for left motor
const int IN2 = 13;   // Direction 2 for left motor
const int IN3 = A1;   // Direction 1 for right motor
const int IN4 = A2;  // Direction 2 for right motor
const int ENB = 3;   // PWM speed control for right motor

// ==================== Threshold and speed parameters ====================
const int SLOW_DIST = 30;  // Slow down when distance <= 30 cm
const int STOP_DIST = 15;  // Stop and detour when distance <= 15 cm
const int NORMAL_SPEED = 200;
const int SLOW_SPEED   = 100;
const int TURN_SPEED   = 150;

void setup() {
  Serial.begin(9600);
  
  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENB, OUTPUT);
}

void loop() {
  float distance = getDistance();
  Serial.print("Distance: ");
  Serial.print(distance);
  Serial.println(" cm");

  if (distance > 0 && distance <= STOP_DIST) {
    // 1. Obstacle too close: stop -> reverse slightly -> turn right to detour
    stopMotors();
    delay(300);
    moveBackward(SLOW_SPEED);
    delay(250);
    turnRight(TURN_SPEED);
    delay(450);  // Adjust this delay to change turning angle (approx 45°~90°)
    stopMotors();
    delay(150);
  } 
  else if (distance > STOP_DIST && distance <= SLOW_DIST) {
    // 2. Approaching obstacle: move slowly
    moveForward(SLOW_SPEED);
  } 
  else {
    // 3. Clear ahead: move at normal speed
    moveForward(NORMAL_SPEED);
  }

  delay(50);  // Prevent ultrasonic echo crosstalk
}

// ==================== Ultrasonic distance measurement function ====================
float getDistance() {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);  // 10 us trigger pulse
  digitalWrite(trigPin, LOW);

  // Read high-level duration of Echo, timeout set to 38000 us (38 ms in PPT)
  long duration = pulseIn(echoPin, HIGH, 38000);
  if (duration == 0) {
    return 999.0;  // Out of measurement range, treat as no obstacle
  }
  return (0.034 * duration) / 2.0;
}

// ==================== Basic motor motion functions ====================
void moveForward(int speedVal) {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  analogWrite(ENA, speedVal);
  analogWrite(ENB, speedVal);
}

void moveBackward(int speedVal) {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  analogWrite(ENA, speedVal);
  analogWrite(ENB, speedVal);
}

void turnRight(int speedVal) {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  analogWrite(ENA, speedVal);
  analogWrite(ENB, speedVal);
}

void stopMotors() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}
