// SEER plug-in module node (Arduino Nano / ATtiny-class with Wire). 2026 reconstruction: NOT compiled or flashed yet.
// Presents the 17-byte identity card at registers 0x00-0x10 and a type-specific register at 0x20.
// This build is a LIGHT module (type 0x01): register 0x20 = brightness 0-255 on a PWM pin.
// To make a different module, change TYPE_ID, NAME and the register handlers. See docs/03-module-standard.md.
#include <Wire.h>

const uint8_t I2C_ADDR = 0x20;            // slot 0; set from jumper pads on the real board
const uint8_t TYPE_ID = 0x01, HW_REV = 1, CHANNELS = 1, INSTANCE = 0;
const char NAME[9] = "LIGHT-A ";          // exactly 8 characters
const uint8_t LED_PIN = 9;

uint8_t card[17];
uint8_t reg = 0;
uint8_t brightness = 0;

void buildCard() {
  card[0] = 'S'; card[1] = 'E'; card[2] = 1;           // magic, protocol version
  card[3] = TYPE_ID; card[4] = HW_REV; card[5] = CHANNELS; card[6] = INSTANCE; card[7] = 0;
  for (uint8_t i = 0; i < 8; i++) card[8 + i] = NAME[i];
  uint8_t x = 0;
  for (uint8_t i = 0; i < 16; i++) x ^= card[i];
  card[16] = x;
}

void onReceive(int count) {
  reg = Wire.read();
  while (Wire.available()) {
    uint8_t v = Wire.read();
    if (reg == 0x20) { brightness = v; analogWrite(LED_PIN, brightness); }
    reg++;
  }
}

void onRequest() {
  // The Pi reads a block: send bytes starting at `reg`.
  for (uint8_t i = 0; i < 17; i++) {
    uint8_t r = reg + i;
    Wire.write(r < 17 ? card[r] : (r == 0x20 ? brightness : 0));
  }
}

void setup() {
  pinMode(LED_PIN, OUTPUT);
  buildCard();
  Wire.begin(I2C_ADDR);
  Wire.onReceive(onReceive);
  Wire.onRequest(onRequest);
}

void loop() {}
