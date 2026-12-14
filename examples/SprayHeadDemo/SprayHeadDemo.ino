// SprayHeadDemo.ino
//
// Finds spray heads on the Feetech servo bus and runs a short test on the first one:
// pixel green, laser 2 s, spray 300 ms, then emergency off for all heads.
//
// Spray head IDs: 16 + 4*B + n   (B = jumper block 0..3; n: 0 spray, 1 laser, 2 pixel, 3 status)
//
// Wiring (ESP32):
//   GPIO17 TX --[1kΩ]--+-- SERVO BUS DATA
//   GPIO18 RX ----------+
//   GND   -------------- GND
//   5 V   -------------- spray head 5 V

#include <Arduino.h>
#include <FeetechBus.h>
#include <FeetechSprayHead.h>

static constexpr int TX_PIN = 17;
static constexpr int RX_PIN = 18;

FeetechBus bus(Serial2);

void setup() {
  Serial.begin(115200);
  delay(200);
  bus.beginPins(1000000, RX_PIN, TX_PIN);

  uint8_t blocks[FeetechSprayHead::MAX_BLOCKS];
  uint8_t n = FeetechSprayHead::scan(bus, blocks, FeetechSprayHead::MAX_BLOCKS);
  Serial.printf("Spray heads found: %u\n", n);
  if (n == 0) return;

  for (uint8_t i = 0; i < n; i++) {
    FeetechSprayHead h(bus, blocks[i]);
    uint16_t model; uint8_t maj, min;
    if (h.readInfo(model, maj, min))
      Serial.printf("  block %u (IDs %u..%u): model 0x%04X = %s, firmware %u.%u\n",
                    h.block(), h.id(FeetechSprayHead::SPRAY), h.id(FeetechSprayHead::STATUS),
                    model, FeetechSprayHead::typeName(FeetechSprayHead::typeOf(model)), maj, min);
  }

  FeetechSprayHead head(bus, blocks[0]);

  Serial.println(head.setAllPixels(0, 255, 0, 64) ? "pixel green" : "pixel: no answer");

  Serial.println(head.setLaser(true) ? "laser ON" : "laser: no answer");
  delay(2000);
  Serial.println(head.setLaser(false) ? "laser OFF" : "laser: no answer");

  Serial.println(head.setSpray(true) ? "spray ON" : "spray: no answer");
  delay(300);
  Serial.println(head.setSpray(false) ? "spray OFF" : "spray: no answer");

  bool on = true;
  if (head.readSpray(on)) Serial.printf("spray reads %s\n", on ? "ON" : "OFF");

  FeetechSprayHead::emergencyOff(bus);   // all heads: spray + laser off (no answer)
  head.pixelsOff();
  Serial.println("done");
}

void loop() {}
