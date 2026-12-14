#pragma once
#include <Arduino.h>
#include "FeetechBus.h"

/**
 * FeetechSprayHead — spray head with its own controller on the Feetech servo bus.
 *
 * The head (RP2040-Zero) behaves like a group of servos. Each head occupies a block
 * of 4 bus IDs; the block B (0..3) is set with two wire jumpers on the head:
 *
 *   ID = 16 + 4*B + n        n: 0 = spray, 1 = laser, 2 = pixel, 3 = head status
 *
 *   B = 0 -> 16..19   B = 1 -> 20..23   B = 2 -> 24..27   B = 3 -> 28..31
 *
 * Registers (same addresses as on a Feetech servo, so the generic bus works):
 *   spray / laser  reg 42 (1 byte): 1 = ON, 0 = OFF; read = current state
 *   pixel          reg 42 (5 bytes): index (0..3, 255 = all), R, G, B, brightness
 *   status         reg 0/1: firmware major/minor, reg 3/4: model number (little-endian)
 *
 * Model number: high byte 0x53 ('S') = spray head, low byte = head type, set with
 * wire jumper J3 on the head: 0x01 = Kit-02 head (Bambu ZC005, 5 V, J3 open),
 * 0x02 = Kit-01 head (Bambu ZC004, 7.4 V from a step-down off 12 V, J3 fitted).
 *
 * The head itself switches spray off after 20 s and the laser after 120 s if no OFF
 * arrives (emergency limit); reg 42 then reads 0 again. On power-up everything is off.
 * Every unicast WRITE is answered with a status packet; this class waits for it and
 * repeats the command if the answer is missing.
 *
 * Emergency stop: never WRITE reg 42 to broadcast 0xFE — on real servos reg 42 is
 * GOAL_POSITION and every pan/tilt servo would drive to position 0. emergencyOff()
 * uses SYNC WRITE (0x83) addressed to the spray and laser IDs of all 4 blocks only;
 * servos with other IDs ignore it. Broadcast packets are never answered.
 */
class FeetechSprayHead {
public:
  enum Func : uint8_t { SPRAY = 0, LASER = 1, PIXEL = 2, STATUS = 3 };

  static constexpr uint8_t  CLASS_BASE    = 16;   // class 1 of the 16-ID scheme
  static constexpr uint8_t  BLOCK_SIZE    = 4;
  static constexpr uint8_t  MAX_BLOCKS    = 4;

  static constexpr uint8_t  REG_CMD       = 0x2A; // 42, same as GOAL_POSITION_L
  static constexpr uint8_t  REG_FW_MAJOR  = 0x00;
  static constexpr uint8_t  REG_FW_MINOR  = 0x01;
  static constexpr uint8_t  REG_MODEL_L   = 0x03;

  static constexpr uint8_t  MODEL_CLASS   = 0x53; // high byte of the model: 'S' = spray head
  enum HeadType : uint8_t { HEAD_UNKNOWN = 0, HEAD_KIT02 = 0x01, HEAD_KIT01 = 0x02 };
  static constexpr uint16_t MODEL_KIT02 = 0x5301; // Kit-02 head (ZC005, 5 V)
  static constexpr uint16_t MODEL_KIT01 = 0x5302; // Kit-01 head (ZC004, 7.4 V)
  static constexpr uint16_t MODEL_SPRAYHEAD_V1 = MODEL_KIT02; // old name, kept for compatibility

  static constexpr uint8_t  PIXEL_ALL     = 255;
  static constexpr uint8_t  MAX_PIXELS    = 4;

  // Emergency limits enforced by the head firmware (documentation for the master)
  static constexpr uint16_t SPRAY_LIMIT_S = 20;
  static constexpr uint16_t LASER_LIMIT_S = 120;

  static uint8_t idFor(uint8_t block, Func f) {
    return (uint8_t)(CLASS_BASE + BLOCK_SIZE * block + f);
  }

  explicit FeetechSprayHead(FeetechBus& bus, uint8_t block = 0);

  uint8_t block() const { return _block; }
  uint8_t id(Func f) const { return idFor(_block, f); }

  // Retries per command after a missing/invalid answer (default 2 -> up to 3 tries)
  void setRetries(uint8_t n) { _retries = n; }

  // Read the status ID and check the model's high byte: true = a spray head answers.
  // The head type (low byte of the model) is stored and returned by headType().
  bool probe();
  HeadType headType() const { return _type; }
  static HeadType typeOf(uint16_t model) {
    return (model >> 8) == MODEL_CLASS ? (HeadType)(model & 0xFF) : HEAD_UNKNOWN;
  }
  static const char* typeName(HeadType t) {
    return t == HEAD_KIT02 ? "Kit 02 (ZC005)" : t == HEAD_KIT01 ? "Kit 01 (ZC004)" : "unknown";
  }
  bool readInfo(uint16_t& model, uint8_t& fwMajor, uint8_t& fwMinor);

  // --- Spray and laser (acknowledged) ---
  bool setSpray(bool on);
  bool setLaser(bool on);
  bool readSpray(bool& on);   // false again after the head's 20 s limit
  bool readLaser(bool& on);   // false again after the head's 120 s limit
  bool allOff();              // spray and laser of this head off

  // --- Pixel (acknowledged) ---
  bool setPixel(uint8_t index, uint8_t r, uint8_t g, uint8_t b, uint8_t brightness = 255);
  bool setAllPixels(uint8_t r, uint8_t g, uint8_t b, uint8_t brightness = 255) {
    return setPixel(PIXEL_ALL, r, g, b, brightness);
  }
  bool pixelsOff() { return setPixel(PIXEL_ALL, 0, 0, 0, 0); }

  // --- Bus-wide helpers ---
  // Spray and laser of ALL spray heads (all 4 blocks) off with one SYNC WRITE.
  // Not acknowledged (broadcast); call it twice if in doubt.
  static bool emergencyOff(FeetechBus& bus);

  // Probe all 4 blocks. Writes found block numbers into blocksOut, returns the count.
  static uint8_t scan(FeetechBus& bus, uint8_t* blocksOut, uint8_t maxOut);

private:
  FeetechBus& _bus;
  uint8_t     _block;
  uint8_t     _retries = 2;
  HeadType    _type = HEAD_UNKNOWN;

  bool writeAck(uint8_t id, const uint8_t* data, uint8_t len);
  bool readOnOff(Func f, bool& on);
};
