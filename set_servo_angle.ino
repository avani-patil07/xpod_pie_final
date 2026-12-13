#include <Servo.h>
#include <stdlib.h>

const int SERVO_PIN = 25;    // servo signal wire
const int MIN_US = 500;     // lower bound (microseconds)
const int MAX_US = 2500;    // upper bound (microseconds)
const int MIN_ANGLE = 0;    // degrees
const int MAX_ANGLE = 180;  // degrees
const long BAUD = 115200;

Servo servo;

char buf[16];               // holds one line of serial input
byte len = 0;
bool tooLong = false;

void handleInput(const char *text) {
  char *end;
  long value = strtol(text, &end, 10);
  bool hasNumber = (end != text);
  while (*end == ' ') end++;            // allow trailing spaces

  if (!hasNumber || *end != '\0') {
    Serial.println(F("Invalid input, send a whole number"));
    return;
  }

  int angle = constrain(value, MIN_ANGLE, MAX_ANGLE);  // clamp to bounds
  int us = map(angle, MIN_ANGLE, MAX_ANGLE, MIN_US, MAX_US);
  servo.writeMicroseconds(us);

  Serial.print(F("Servo set to "));
  Serial.print(angle);
  Serial.print(F(" deg ("));
  Serial.print(us);
  Serial.println(F(" us)"));
}

void setup() {
  Serial.begin(BAUD);
  // Passing the bounds here matters: the default limits are 544-2400 us
  servo.attach(SERVO_PIN, MIN_US, MAX_US);
  servo.writeMicroseconds((MIN_US + MAX_US) / 2);   // start centered (1500 us)
  Serial.println(F("Enter an angle from 0 to 180"));
}

void loop() {
  while (Serial.available() > 0) {
    char c = Serial.read();

    if (c == '\n' || c == '\r') {       // end of line
      if (tooLong) {
        Serial.println(F("Input too long, ignored"));
      } else if (len > 0) {
        buf[len] = '\0';
        handleInput(buf);
      }
      len = 0;
      tooLong = false;
    } else if (len < sizeof(buf) - 1) {
      buf[len++] = c;
    } else {
      tooLong = true;
    }
  }
}