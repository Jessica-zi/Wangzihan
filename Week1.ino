#include <LiquidCrystal.h>  // LCD library

// LCD pins
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// L298N pins
#define IN1 A1
#define IN2 A2
#define IN3 A3
#define IN4 A4

#define ENA 3
#define ENB 2

void setup()
{
  // Set motor pins as output
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);

  // Initialize LCD
  lcd.begin(16, 2);

  // Car move forward
  analogWrite(ENA, 180);
  analogWrite(ENB, 220);
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);

  // Record start time
  unsigned long startTime = millis();

  // Run for 10 seconds
  while (millis() - startTime < 10000)
  {
    int seconds = (millis() - startTime) / 1000;

    // Show time on LCD
    lcd.setCursor(0, 0);
    lcd.print("Time: ");
    lcd.print(seconds);
    lcd.print(" sec");

    delay(100);
  }

  // Stop after 10 seconds
  digitalWrite(ENA, LOW);
  digitalWrite(ENB, LOW);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);

  // Display finished message
  lcd.setCursor(0, 0);
  lcd.print("Time: 10 sec");
}

void loop()
{
  // Do not repeat the program
}
