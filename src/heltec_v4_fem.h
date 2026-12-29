#pragma once

#include <Arduino.h>

// The amplifier between radio chip and antenna of the Heltec WiFi LoRa 32 V4.
//
// The V4.2 has a GC1109, the V4.3 a KCT8103L. Both need a supply and an enable
// line, and one more line that has to be high while sending:
//
//              supply   enable (CSD)   high while sending   switched by DIO2
//   GC1109     GPIO7    GPIO2          GPIO46 (CPS)         CTX
//   KCT8103L   GPIO7    GPIO2          GPIO5  (CTX)         CPS
//
// The third line can stay high for good. The radio chip switches between
// sending and receiving with its DIO2, so nothing has to happen at runtime.
// While receiving, the GC1109 does not look at the line, and the KCT8103L
// bypasses its receive amplifier. The gateway then receives like the V3 does,
// and a strong transmitter nearby does not overload it.
//
// With the lines open the amplifier stays in receive mode while the radio chip
// sends, and next to nothing reaches the antenna.
namespace HeltecV4Fem {

enum class Chip : uint8_t { None, Gc1109, Kct8103l };

constexpr int PIN_SUPPLY = 7;
constexpr int PIN_ENABLE = 2;
constexpr int PIN_GC1109_CPS = 46;
constexpr int PIN_KCT8103L_CTX = 5;

constexpr int8_t RADIO_MIN_DBM = -9;  // SX1262

// How much more power leaves the antenna socket than the radio chip sends, for
// up to 11 dBm from the chip. GC1109: measured by the Meshtastic project.
// KCT8103L: 12 to 14 dB are given for boards with it; the highest value is used,
// so that the antenna never gets more than was set.
inline int8_t gainDb(Chip chip) {
  switch (chip) {
    case Chip::Gc1109:   return 11;
    case Chip::Kct8103l: return 14;
    default:             return 0;
  }
}

// Can the antenna power be set as low as this?
inline bool reachable(Chip chip, int8_t antennaDbm) {
  return antennaDbm - gainDb(chip) >= RADIO_MIN_DBM;
}

// What the radio chip has to send for this power at the antenna.
inline int8_t radioPowerDbm(Chip chip, int8_t antennaDbm) {
  return reachable(chip, antennaDbm) ? (int8_t)(antennaDbm - gainDb(chip)) : RADIO_MIN_DBM;
}

// Finds out which amplifier it is and switches it on. Call before the radio starts.
inline Chip begin() {
  pinMode(PIN_SUPPLY, OUTPUT);
  digitalWrite(PIN_SUPPLY, HIGH);
  // The KCT8103L pulls its enable pin up, the GC1109 pulls it down.
  pinMode(PIN_ENABLE, INPUT);
  delay(5);
  const Chip chip = digitalRead(PIN_ENABLE) == HIGH ? Chip::Kct8103l : Chip::Gc1109;

  const int sendPin = chip == Chip::Kct8103l ? PIN_KCT8103L_CTX : PIN_GC1109_CPS;
  pinMode(sendPin, OUTPUT);
  digitalWrite(sendPin, HIGH);
  pinMode(PIN_ENABLE, OUTPUT);
  digitalWrite(PIN_ENABLE, HIGH);
  return chip;
}

}  // namespace HeltecV4Fem
