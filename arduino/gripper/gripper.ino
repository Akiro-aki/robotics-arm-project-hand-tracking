// Gripper firmware for webcam hand control.
// Receives lines like "G120\n" over USB serial (115200 baud) and moves the
// gripper servo to that angle, clamped to a safe range.
//
// Test from the Arduino Serial Monitor (115200, "Newline" line ending):
//   G90   -> gripper to 90 degrees, replies "OK G90"
//
// Wiring: gripper servo signal -> pin 9. Servo power from an external 5-6 V
// supply (>= 3 A); connect the supply GND to Arduino GND.

#include <Servo.h>

// ---- Tune these for your gripper so the jaws never push against their stop.
const int GRIP_PIN  = 9;
const int GRIP_MIN  = 60;   // most-closed safe angle
const int GRIP_MAX  = 150;  // most-open safe angle
const int GRIP_BOOT = GRIP_MAX; // start open

Servo gripper;
char buf[16];
byte len = 0;

void handleLine(const char *line) {
  if (line[0] == '\0') return;
  char cmd = line[0];
  int value = atoi(line + 1);

  switch (cmd) {
    case 'G':
    case 'g':
      value = constrain(value, GRIP_MIN, GRIP_MAX);
      gripper.write(value);
      Serial.print("OK G");
      Serial.println(value);
      break;
    // Room for more joints later, e.g.:
    // case 'B': base.write(constrain(value, 0, 180)); break;
    // case 'S': shoulder.write(...); break;
    default:
      Serial.print("ERR ");
      Serial.println(line);
  }
}

void setup() {
  Serial.begin(115200);
  gripper.attach(GRIP_PIN);
  gripper.write(GRIP_BOOT);
  Serial.println("READY");
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      buf[len] = '\0';
      handleLine(buf);
      len = 0;
    } else if (len < sizeof(buf) - 1) {
      buf[len++] = c;
    }
  }
}
