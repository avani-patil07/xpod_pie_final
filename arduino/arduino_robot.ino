#include <Servo.h>

// J1, J2, J3 pins for each leg.
// -1 = not connected. NEVER use 0 or 1: those are the USB serial pins (RX/TX).
const int LEG_PINS[6][3] = {
  {42, 44, 52},     // leg 1 middle right   <- put your test servo's pin here
  {46, 48, 50},     // leg 2 front right
  {7, 6, 3},  // leg 3 front left
  {4, 5, 2},  // leg 4 middle left
  {8, 9, 12},  // leg 5 back left
  {10, 11, 13},  // leg 6 back right
};

// Mechanical offset in degrees for J1, J2, J3 of each leg.
// A commanded angle of 0 moves the servo to this angle instead.
// Positive = servo is told to go further; negative = less. Fractions are fine.
const float LEG_OFFSETS[6][3] = {
  {-2.0, 5.0, 9.0},  // leg 1
  {4.0, 0.0, 6.0},  // leg 2
  {-2.0, 3.0, 4.0},  // leg 3
  {-5.0, 10.0, 4.0},  // leg 4
  {-2.0, 8.0, 4.0},  // leg 5
  {-4.0, 7.0, 10.0},  // leg 6
};

Servo servos[6][3];

// Start-up pose in degrees for J1, J2, J3 (LEG_OFFSETS are added on top)
const float START_ANGLES[3] = {90.0, 120, 70.0};

void setup() {
  Serial.begin(115200);
  for (int leg = 0; leg < 6; leg++) {
    for (int joint = 0; joint < 3; joint++) {
      if (LEG_PINS[leg][joint] >= 0) {
        // 500-2500 matches the range used in WriteAngle()
        servos[leg][joint].attach(LEG_PINS[leg][joint], 500, 2500);
        WriteAngle(servos[leg][joint], START_ANGLES[joint] + LEG_OFFSETS[leg][joint]);
      }
    }
  }
  Serial.println("READY");
}

String lineBuf;

void loop() {
  // non-blocking: collect characters, handle a line only when it is complete
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      HandleLine(lineBuf);
      lineBuf = "";
    } else if (c != '\r' && lineBuf.length() < 200) {
      lineBuf += c;
    }
  }
}

void HandleLine(String line) {
  line.trim();

  int start = 0;
  while (start < (int)line.length()) {
    int end = line.indexOf(';', start);
    if (end == -1) end = line.length();
    ApplyLeg(line.substring(start, end));
    start = end + 1;
  }
}

// Moves one leg
void ApplyLeg(String piece) {
  if (!piece.startsWith("L")) return;
  int colon = piece.indexOf(':');
  if (colon == -1) return;
  int comma1 = piece.indexOf(',', colon + 1);
  if (comma1 == -1) return;
  int comma2 = piece.indexOf(',', comma1 + 1);
  if (comma2 == -1) return;

  int leg = piece.substring(1, colon).toInt();
  if (leg < 1 || leg > 6) return;

  float angles[3] = {
    piece.substring(colon + 1, comma1).toFloat(),
    piece.substring(comma1 + 1, comma2).toFloat(),
    piece.substring(comma2 + 1).toFloat()
  };

  for (int joint = 0; joint < 3; joint++) {
    if (LEG_PINS[leg - 1][joint] >= 0) {
      if (joint == 0) {
        angles[joint] = 180 - angles[joint];
      }
      WriteAngle(servos[leg - 1][joint], angles[joint] + LEG_OFFSETS[leg - 1][joint]);
    }
  }
}

// Fractional degrees with microseconds
void WriteAngle(Servo &s, float angle) {
  angle = constrain(angle, 0, 180);
  s.writeMicroseconds(500 + angle * (2500 - 500) / 180.0);
}