// SEER thruster controller (Arduino Uno/Nano class). 2026 reconstruction: NOT compiled or flashed yet.
// Receives lines "T,u1,u2,u3,u4,u5,u6\n" (microseconds, order FL FR RL RR VL VR) from the Pi at 115200 baud.
// Failsafe: no valid line for 500 ms -> all ESCs neutral. Leak input HIGH -> neutral, latched until power-cycle.
#include <Servo.h>

const uint8_t ESC_PINS[6] = {3, 5, 6, 9, 10, 11};
const uint8_t LEAK_PIN = 2;               // external pull-down; leak probe pulls it HIGH when wet
const uint16_t NEUTRAL = 1500, MIN_US = 1100, MAX_US = 1900;
const unsigned long SILENCE_MS = 500;

Servo esc[6];
unsigned long lastGood = 0;
bool leakLatched = false;
char buf[64];
uint8_t n = 0;

void allNeutral() { for (uint8_t i = 0; i < 6; i++) esc[i].writeMicroseconds(NEUTRAL); }

void setup() {
  Serial.begin(115200);
  pinMode(LEAK_PIN, INPUT);
  for (uint8_t i = 0; i < 6; i++) esc[i].attach(ESC_PINS[i]);
  allNeutral();                            // ESCs need ~2 s of neutral at power-up to arm
  delay(2000);
  lastGood = millis();
}

void apply(const char* line) {
  if (line[0] != 'T' || line[1] != ',') return;
  int vals[6]; uint8_t k = 0;
  const char* p = line + 2;
  while (k < 6) {
    char* end;
    long v = strtol(p, &end, 10);
    if (end == p) return;                   // malformed: ignore the whole line
    vals[k++] = (int)constrain(v, MIN_US, MAX_US);
    if (*end == ',') p = end + 1; else { p = end; break; }
  }
  if (k != 6) return;
  lastGood = millis();
  if (leakLatched) return;
  for (uint8_t i = 0; i < 6; i++) esc[i].writeMicroseconds(vals[i]);
}

void loop() {
  if (digitalRead(LEAK_PIN) == HIGH) leakLatched = true;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') { buf[n] = 0; apply(buf); n = 0; }
    else if (n < sizeof(buf) - 1) buf[n++] = c;
    else n = 0;                             // overlong line: drop it
  }
  if (leakLatched || millis() - lastGood > SILENCE_MS) allNeutral();
}
