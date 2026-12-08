#include <Servo.h>
#include <stdlib.h>
#include <ctype.h>

// ROS 2 Lab 2 / Lab 3: two physical SG90 servos.
// Serial input: newline-terminated CSV angles in degrees at 115200 baud.
// Accepts 2, 4 or 5 values; only the first two drive physical servos.
Servo baseServo;
Servo shoulderServo;
const int BASE_PIN = 9;
const int SHOULDER_PIN = 10;
const int MIN_ANGLE = 0;
const int MAX_ANGLE = 180;
char line[80];
size_t used = 0;
bool overflow = false;

void applyCommand(char *p) {
  long angles[5];
  int count = 0;
  while (true) {
    while (*p == ' ' || *p == '\t') p++;
    if (*p == '\0' || count >= 5) return;
    char *end;
    long value = strtol(p, &end, 10);
    if (end == p || value < MIN_ANGLE || value > MAX_ANGLE) return;
    angles[count++] = value;
    p = end;
    while (*p == ' ' || *p == '\t') p++;
    if (*p == '\0') break;
    if (*p != ',') return;
    p++;
  }
  if (count != 2 && count != 4 && count != 5) return;
  baseServo.write((int)angles[0]);
  shoulderServo.write((int)angles[1]);
}

void setup() {
  Serial.begin(115200);
  baseServo.write(90);
  shoulderServo.write(90);
  baseServo.attach(BASE_PIN);
  shoulderServo.attach(SHOULDER_PIN);
}

void loop() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      if (!overflow && used > 0) {
        line[used] = '\0';
        applyCommand(line);
      }
      used = 0;
      overflow = false;
    } else if (!overflow) {
      if (used < sizeof(line) - 1) line[used++] = c;
      else overflow = true;
    }
  }
}
