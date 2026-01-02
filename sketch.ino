// Leonardo: Adalight UART -> APA102 SPI bridge (résilient)
// Compatible Hyperion NG (Adalight / Lightberry APA102)
// Baud 115200, SPI mode 0, MSB-first, frames APA102

#include <SPI.h>

#define NUM_LEDS 150
#define GLOBAL_BRIGHTNESS 31
#define TIMEOUT 15000
#define STARTUP_DELAY 2000  // éviter le reset USB initial

enum State { SEEK_A, SEEK_D, SEEK_A2, READ_LENCHK, READ_PIXELS };
State state = SEEK_A;

uint16_t frameLedCount = 0;      // n fourni par Hyperion (clampé)
uint16_t pixelsNeeded = 0;       // 3 * frameLedCount
uint16_t pixelsRead = 0;         // octets RGB lus
uint8_t lenHi = 0, lenLo = 0, chk = 0;

uint8_t rgb[NUM_LEDS * 3];
unsigned long lastUpdate = 0;

void setup() {
  Serial.begin(115200);
  delay(STARTUP_DELAY);

  SPI.begin();
  SPI.setDataMode(SPI_MODE0);
  SPI.setBitOrder(MSBFIRST);
  SPI.setClockDivider(SPI_CLOCK_DIV2); // ~8 MHz

  // Test RGB
  sendAll(255,0,0); delay(600);
  sendAll(0,255,0); delay(600);
  sendAll(0,0,255); delay(600);
  sendAll(0,0,0);   delay(300);

  lastUpdate = millis();
}

inline void sendAPA102FrameStart() {
  SPI.transfer(0x00); SPI.transfer(0x00);
  SPI.transfer(0x00); SPI.transfer(0x00);
}

inline void sendAPA102FrameEnd(uint16_t leds) {
  // Footer basé sur le nombre réel de LEDs du frame
  uint16_t endBytes = (leds + 15) / 16;
  for (uint16_t i = 0; i < endBytes; i++) {
    SPI.transfer(0xFF);
  }
}

inline void sendAPA102Led(uint8_t r, uint8_t g, uint8_t b) {
  SPI.transfer(0xE0 | (GLOBAL_BRIGHTNESS & 0x1F));
  SPI.transfer(b); SPI.transfer(g); SPI.transfer(r);
}

void flushAPA102(uint16_t leds) {
  sendAPA102FrameStart();
  for (uint16_t i = 0; i < leds; i++) {
    uint8_t r = rgb[3*i + 0];
    uint8_t g = rgb[3*i + 1];
    uint8_t b = rgb[3*i + 2];
    sendAPA102Led(r, g, b);
  }
  sendAPA102FrameEnd(leds);
}

void sendAll(uint8_t r,uint8_t g,uint8_t b){
  sendAPA102FrameStart();
  for (uint16_t i = 0; i < NUM_LEDS; i++) {
    sendAPA102Led(r,g,b);
  }
  sendAPA102FrameEnd(NUM_LEDS);
}

void fadeToBlack(uint16_t leds, uint16_t steps, uint16_t delayMs) {
  for (uint16_t s = steps; s > 0; s--) {
    sendAPA102FrameStart();
    for (uint16_t i = 0; i < leds; i++) {
      uint8_t r = (rgb[3*i+0] * s) / steps;
      uint8_t g = (rgb[3*i+1] * s) / steps;
      uint8_t b = (rgb[3*i+2] * s) / steps;
      sendAPA102Led(r,g,b);
    }
    sendAPA102FrameEnd(leds);
    delay(delayMs);
  }
  sendAll(0,0,0); // finir éteint
}

void loop() {
  // Parser résilient: consomme byte par byte pour ne jamais bloquer Hyperion
  while (Serial.available()) {
    uint8_t c = Serial.read();

    switch (state) {
      case SEEK_A:
        if (c == 'A') state = SEEK_D;
        break;

      case SEEK_D:
        if (c == 'd') state = SEEK_A2;
        else state = SEEK_A; // resync
        break;

      case SEEK_A2:
        if (c == 'a') state = READ_LENCHK;
        else state = SEEK_A; // resync
        break;

      case READ_LENCHK:
        // Lire 3 octets: lenHi, lenLo, chk
        lenHi = c;
        if (!readByteBlocking(lenLo)) { state = SEEK_A; break; }
        if (!readByteBlocking(chk))   { state = SEEK_A; break; }

        if (chk != (uint8_t)(lenHi ^ lenLo ^ 0x55)) {
          // Mauvaise checksum -> resync
          state = SEEK_A;
          break;
        }

        {
          uint16_t n = (uint16_t(lenHi) << 8) | lenLo;
          frameLedCount = (n > NUM_LEDS) ? NUM_LEDS : n;
          pixelsNeeded = frameLedCount * 3;
          pixelsRead = 0;
          state = READ_PIXELS;
        }
        break;

      case READ_PIXELS:
        // Remplir rgb[] tant qu'on n'a pas 3*frameLedCount octets
        rgb[pixelsRead++] = c;

        if (pixelsRead >= pixelsNeeded) {
          // Si Hyperion a envoyé plus que nécessaire (n > NUM_LEDS), on discard le surplus
          uint32_t surplus = ((uint16_t(lenHi) << 8) | lenLo) * 3 - pixelsNeeded;
          while (surplus && Serial.available()) { Serial.read(); surplus--; }

          flushAPA102(frameLedCount);
          lastUpdate = millis();

          // Revenir au début pour la trame suivante
          state = SEEK_A;
        }
        break;
    }
  }

  // Timeout: extinction si aucune trame récente
  if (millis() - lastUpdate > TIMEOUT) {
    fadeToBlack(frameLedCount, 20, 30); // 20 étapes, 30 ms chacune (~600 ms)
    lastUpdate = millis();
  }
}

// Lecture bloquante d'un octet, courte (50 ms), pour compléter len/chk proprement
bool readByteBlocking(uint8_t &out) {
  unsigned long start = millis();
  while (!Serial.available()) {
    if (millis() - start > 50) return false;
  }
  out = Serial.read();
  return true;
}
