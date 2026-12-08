#include <Arduino.h>
#include <ESP32Servo.h>

Servo continuousServo;
const int SERVO_PIN = 4;
const int STOP_PULSE = 1500; // 零位/静止脉宽（若有零漂可微调，如 1515）

void setup() {
  continuousServo.attach(SERVO_PIN, 500, 2500);
}

void loop() {
  // 1. 静止
  continuousServo.writeMicroseconds(STOP_PULSE);
  delay(2000);

  // 2. 正转全速 (1000us ~ 2000us)
  continuousServo.writeMicroseconds(1600);
  delay(2000);

  // 3. 正转慢速
  continuousServo.writeMicroseconds(1800);
  delay(2000);

  continuousServo.writeMicroseconds(STOP_PULSE);
  delay(2000);

  // 4. 反向全速
  continuousServo.writeMicroseconds(1400);
  delay(2000);

  continuousServo.writeMicroseconds(1200);
  delay(2000);
}