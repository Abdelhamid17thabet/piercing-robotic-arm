// Moves the four servos of the piercing arm to the angles sent by MATLAB.
// Each message is four bytes, one angle from 0 to 180 for each joint, at 9600 baud.
#include <Servo.h>

const int JOINTS = 4;
const int SERVO_PINS[JOINTS] = {3, 5, 6, 9};
const int READY_PIN = 2;  // LOW while this robot works, HIGH when the other robot may move

// MATLAB waits 2 s between movements, so the robot is only finished after a longer silence.
const unsigned long FINISHED_AFTER_MS = 3000;
// The four bytes of one message arrive together. Older leftovers are thrown away.
const unsigned long MESSAGE_GAP_MS = 50;

Servo servos[JOINTS];
byte message[JOINTS];
int received = 0;
bool working = false;
unsigned long lastByte = 0;

void setup() {
  Serial.begin(9600);
  for (int i = 0; i < JOINTS; i++) {
    servos[i].attach(SERVO_PINS[i]);
  }
  pinMode(READY_PIN, OUTPUT);
  digitalWrite(READY_PIN, HIGH);
}

void loop() {
  if (Serial.available() > 0) {
    if (millis() - lastByte > MESSAGE_GAP_MS) {
      received = 0;
    }
    message[received++] = Serial.read();
    lastByte = millis();
    if (received == JOINTS) {
      received = 0;
      working = true;
      digitalWrite(READY_PIN, LOW);
      for (int i = 0; i < JOINTS; i++) {
        servos[i].write(constrain(message[i], 0, 180));
      }
    }
  } else if (working && millis() - lastByte > FINISHED_AFTER_MS) {
    working = false;
    digitalWrite(READY_PIN, HIGH);
  }
}
