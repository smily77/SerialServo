#include "FeetechSprayHead.h"

FeetechSprayHead::FeetechSprayHead(FeetechBus& bus, uint8_t block)
: _bus(bus), _block(block < MAX_BLOCKS ? block : 0) {}

// WRITE (0x03) to reg 42 and wait for the head's status packet.
bool FeetechSprayHead::writeAck(uint8_t id, const uint8_t* data, uint8_t len) {
  if (!data || len == 0 || len > 8) return false;
  uint8_t buf[1 + 8];
  buf[0] = REG_CMD;
  memcpy(&buf[1], data, len);

  for (uint8_t attempt = 0; attempt <= _retries; attempt++) {
    if (!_bus.writePacket(id, 0x03 /*WRITE*/, buf, (uint8_t)(len + 1))) return false;
    uint8_t err = 0;
    uint8_t plen = 0;
    if (_bus.readStatusPacket(id, &err, nullptr, &plen) && err == 0) return true;
  }
  return false;
}

bool FeetechSprayHead::readOnOff(Func f, bool& on) {
  uint8_t v = 0;
  if (!_bus.readData(id(f), REG_CMD, 1, &v)) return false;
  on = (v != 0);
  return true;
}

bool FeetechSprayHead::probe() {
  uint16_t model = 0;
  uint8_t maj = 0, min = 0;
  if (!readInfo(model, maj, min) || (model >> 8) != MODEL_CLASS) return false;
  _type = typeOf(model);
  return true;
}

bool FeetechSprayHead::readInfo(uint16_t& model, uint8_t& fwMajor, uint8_t& fwMinor) {
  const uint8_t sid = id(STATUS);
  uint8_t fw[2] = {0, 0};
  uint8_t m[2]  = {0, 0};
  if (!_bus.readData(sid, REG_FW_MAJOR, 2, fw)) return false;
  if (!_bus.readData(sid, REG_MODEL_L, 2, m)) return false;
  fwMajor = fw[0];
  fwMinor = fw[1];
  model = (uint16_t)m[0] | ((uint16_t)m[1] << 8);
  return true;
}

bool FeetechSprayHead::setSpray(bool on) {
  const uint8_t v = on ? 1 : 0;
  return writeAck(id(SPRAY), &v, 1);
}

bool FeetechSprayHead::setLaser(bool on) {
  const uint8_t v = on ? 1 : 0;
  return writeAck(id(LASER), &v, 1);
}

bool FeetechSprayHead::readSpray(bool& on) { return readOnOff(SPRAY, on); }
bool FeetechSprayHead::readLaser(bool& on) { return readOnOff(LASER, on); }

bool FeetechSprayHead::allOff() {
  // Try both even if the first fails: never leave the laser on because spray failed.
  const bool s = setSpray(false);
  const bool l = setLaser(false);
  return s && l;
}

bool FeetechSprayHead::setPixel(uint8_t index, uint8_t r, uint8_t g, uint8_t b,
                                uint8_t brightness) {
  if (index != PIXEL_ALL && index >= MAX_PIXELS) return false;
  const uint8_t d[5] = { index, r, g, b, brightness };
  return writeAck(id(PIXEL), d, 5);
}

bool FeetechSprayHead::emergencyOff(FeetechBus& bus) {
  // Only the spray and laser IDs of all blocks: real servos (IDs 1..15) are not listed
  // and ignore the packet, so no GOAL_POSITION is touched.
  uint8_t ids[2 * MAX_BLOCKS];
  uint8_t data[2 * MAX_BLOCKS];
  uint8_t n = 0;
  for (uint8_t b = 0; b < MAX_BLOCKS; b++) {
    ids[n] = idFor(b, SPRAY); data[n] = 0; n++;
    ids[n] = idFor(b, LASER); data[n] = 0; n++;
  }
  return bus.syncWrite(REG_CMD, 1, n, ids, data);
}

uint8_t FeetechSprayHead::scan(FeetechBus& bus, uint8_t* blocksOut, uint8_t maxOut) {
  uint8_t found = 0;
  for (uint8_t b = 0; b < MAX_BLOCKS; b++) {
    FeetechSprayHead h(bus, b);
    if (h.probe()) {
      if (blocksOut && found < maxOut) blocksOut[found] = b;
      found++;
    }
  }
  return found;
}
