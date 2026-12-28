// ==================== L298N Motor Pins ====================
// HC-05 TXD -> Arduino RX (D0)
// HC-05 RXD -> Voltage divider -> Arduino TX (D1)
const int ENA = 11;   // PWM speed control for left motor (separated from Bluetooth pins)
const int IN1 = 12;   // Direction 1 for left motor
const int IN2 = 13;   // Direction 2 for left motor
const int IN3 = A1;   // Direction 1 for right motor
const int IN4 = A2;   // Direction 2 for right motor
const int ENB = 3;    // PWM speed control for right motor

int moveSpeed = 200; // Default moving speed (0~255)
int turnSpeed = 150; // Default turning speed

void setup() {
  Serial.begin(9600);  // Default baud rate of HC-05 is usually 9600

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENB, OUTPUT);

  stopMotors();
}

void loop() {
  if (Serial.available() > 0) {
    char cmd = Serial.read();

    switch (cmd) {
      case 'F':  // Forward
      case 'f':
        moveForward(moveSpeed);
        break;

      case 'B':  // Backward
      case 'b':
        moveBackward(moveSpeed);
        break;

      case 'L':  // Left turn
      case 'l':
        turnLeft(turnSpeed);
        break;

      case 'R':  // Right turn
      case 'r':
        turnRight(turnSpeed);
        break;

      case 'S':  // Stop
      case 's':
        stopMotors();
        break;

      case '1':
        moveSpeed = 120;
        turnSpeed = 110;
        break;
      case '2':
        moveSpeed = 160;
        turnSpeed = 140;
        break;
      case '3':
        moveSpeed = 210;
        turnSpeed = 170;
        break;

      default:
        // Ignore invalid characters such as \r, \n to prevent unexpected stop
        break;
    }
  }
}

// ==================== Motor control functions ====================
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

void turnLeft(int speedVal) {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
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
